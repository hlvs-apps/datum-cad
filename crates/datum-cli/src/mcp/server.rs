//! The protocol side: which tools there are, what the agent reads about them, and how a call
//! becomes an answer.

use std::borrow::Cow;
use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Instant;

use base64::Engine;
use rmcp::handler::server::common::schema_for_type;
use rmcp::model::{
    CallToolRequestParams, CallToolResponse, CallToolResult, CancelledNotificationParam,
    ContentBlock, Implementation, InitializeRequestParams, InitializeResult, ListToolsResult,
    PaginatedRequestParams, ProtocolVersion, ServerCapabilities, ServerConfig, Tool,
    ToolAnnotations,
};
use rmcp::schemars::JsonSchema;
use rmcp::service::{NotificationContext, Peer, RequestContext, RoleServer};
use rmcp::{ErrorData, ServerHandler};
use serde::de::DeserializeOwned;
use serde_json::{Map, Value};

use super::args::*;
use super::push::CAPABILITY;
use super::tools::{Reply, Tools};

const INSTRUCTIONS: &str = "\
datum viewer: shows a datum CAD design to the user in the browser while you edit its source, \
and brings you what the user says about it. You cannot see the model, the user can: they click a \
face or a hole, type \"make this 2 mm bigger\", and you get the text together with the source \
line that made what they clicked.

The loop:
1. open(design) builds the design and returns a link. Give the link to the user.
2. Messages of the user: either they arrive by themselves as <channel> events of this server \
(kind=\"message\", with a message_id), or you fetch them with inbox. open tells you which. An \
event of kind=\"notice\" asks you to call inbox with its push_code; do that once and messages \
arrive by themselves from then on.
3. Edit the .datum source at the line the message names. The viewer never changes source.
4. show() builds the edited source. On REJECTED, fix the errors it prints and call show again. \
The viewer does not notice edits by itself.
5. reply(message_id, text): say in a sentence or two what you changed. Answer every message.

The user can also try other values for the design's parameters in a panel, and sees the model with \
them. That changes no source. Values they want to keep arrive as a message that names for each the \
source line, the old and the new value: write them there. An answer that starts with TRIED VALUES is \
about a build with values the user is trying, so its numbers are not those of the source. TRIED \
VALUES FAIL means that only such values break the last build: then there is nothing for you to fix.

When it is not clear what a message means, user_view(message_id) gives you pictures of what the \
user saw when they clicked, with the selected things in red, blue and so on.

Ask instead of guessing: measure, lookup and section give exact numbers from the geometry, and \
are always better than judging a picture (render draws one, with a legend). Use layout to point the user at what you mean \
(hide, highlight, camera, cut plane) or to show how an assembly goes together (explode, step).

Names: a part (2101_kopf), a construction step (bore_hole), a source line (kopf.datum:42), or an \
id from an earlier answer (face:12@3 means face 12 of build 3; ids change with every build). \
Lengths are mm, angles degrees, Z is up. An answer marked STALE is about older source.";

/// The server of one client connection.
pub struct Server {
    pub tools: Arc<Tools>,
}

fn tool<T: JsonSchema + std::any::Any>(
    name: &'static str,
    title: &'static str,
    description: &'static str,
    read_only: bool,
) -> Tool {
    let mut tool = Tool::new(name, description, schema_for_type::<T>());
    tool.title = Some(title.to_string());
    tool.annotations = Some(
        ToolAnnotations::new()
            .read_only(read_only)
            .destructive(false)
            .open_world(false),
    );
    tool
}

fn tool_list() -> Vec<Tool> {
    vec![
        tool::<OpenArgs>(
            "open",
            "Open a design in the viewer",
            "Show a datum design (.datum) to the user in the browser. Use it first, and again to \
             switch to another design. Builds the design and waits. Returns the link to give to \
             the user, the parts with sizes and source lines, warnings or errors, and how the \
             user's messages will reach you. If the source has errors the viewer is open all the \
             same: fix them and call show.",
            false,
        ),
        tool::<NoArgs>(
            "show",
            "Build the edited source and show it",
            "Call this after every edit of the .datum source: the viewer does not notice edits. \
             Builds and waits for the end (seconds, minutes for a big assembly). Returns OK with \
             the parts and how many faces know their source line, or REJECTED with the errors as \
             `datum check` prints them, CRASHED, or TIMED OUT. On a failure the user keeps seeing \
             the last good build, marked as out of date. Values the user has sent you are over \
             with this call: from here on the viewer has the source's, and the answer names those \
             the source does not have (NOT IN THE SOURCE). Values they are still trying stay on \
             their screen (TRIED VALUES); if the build fails for them alone, there is nothing for \
             you to fix (TRIED VALUES FAIL). Does not check clearances or strength: `datum build` \
             and `datum assembly` do.",
            false,
        ),
        tool::<LayoutArgs>(
            "layout",
            "Set up the user's view",
            "Direct the user's eyes: hide parts or show only some, mark things, set the camera, \
             colour by part or by construction step, cut the model open, pull an assembly apart \
             (explode) or show a step of its mounting (step). Use it before you ask the user \
             about a place, or to show what you changed or how it goes together. Each call \
             replaces the whole earlier layout: what you leave out goes back to normal, except \
             the camera, which then stays where the user has it. Kept over rebuilds, but for a \
             step: a new build begins with all parts in place. The user can change everything \
             afterwards. Things are named by part, construction step, source line \
             (plate.datum:42) or current id (node:4@3; face:12@3 stands for the whole step that \
             made the face). Returns what was applied; a name that does not exist comes back \
             with the closest ones. The first step after a build waits for the search for the \
             mounting order (minutes for a big assembly), and then says what is done in it. If \
             that is longer than you can wait, call it again later: the search goes on. explode \
             never waits.",
            false,
        ),
        tool::<InboxArgs>(
            "inbox",
            "Wait for messages of the user",
            "Get what the user wrote in the viewer, waiting for it if nothing is there. Use it \
             when you would otherwise end your turn. Every message comes once, with its text and, \
             for each thing the user had selected, the breadcrumb, the source line and its code, \
             the call that made it, the exact face (kind, size, position), where they clicked, \
             whether the build has changed since, and what their view shows. Values they tried in \
             the parameter panel and want in the source come with the source line, the old and the \
             new value. Returns at once when there is a message; empty after wait_seconds is normal, just call again. Messages \
             are never lost between calls. A call may be put into the background by your client \
             when it waits long; its result then comes to you when the user writes. If messages \
             arrive as <channel> events you do not need this tool.",
            false,
        ),
        tool::<ReplyArgs>(
            "reply",
            "Answer a message of the user",
            "Show a text to the user under their message. Use it after show has built the change, \
             or to ask back. Answer every message, also when you decided against a change. Several \
             answers to one message are kept in order.",
            false,
        ),
        tool::<UserViewArgs>(
            "user_view",
            "See what the user saw at their clicks",
            "Pictures of the 3D view as the user had it when they clicked what a message is \
             about. Use it when the words of the message and the facts about the selected things \
             do not settle what the user means: which side, which of several, what \"next to \
             it\", \"here\" or \"like that\" points at. You get one picture per selected thing, in \
             the order of the clicks, each from the user's camera at that click, with their cut and \
             with the parts apart as they had them; for a message without a selection one picture \
             of their view. The selected things \
             have strong colours that nothing else has, the same in every picture: red the \
             first, blue the second, then green, magenta, orange, purple. The other steps of \
             their parts are light, cut material is dark gray. A ring with a cross marks the \
             click. The text before each picture says what every colour is, with its source line. \
             By default only the parts something was selected in are drawn; with others = true \
             also everything around them. The pictures are of the build the user clicked on, also \
             after you have called show; they are kept until you reply. One answer has at most 8; \
             it says what is left out and how to get it. Sizes are not to be read off them: use \
             measure.",
            true,
        ),
        tool::<LookupArgs>(
            "lookup",
            "What is at a point",
            "Find out what a point in space belongs to: the part, the construction step and its \
             source line, and the exact face there (or the nearest one, with the distance). Use \
             it to find the source of a place you know by its coordinates, and to get face and \
             edge ids for measure. Exact, from the geometry.",
            true,
        ),
        tool::<MeasureArgs>(
            "measure",
            "Measure exactly",
            "Exact numbers from the geometry: between a and b the smallest distance and where it \
             is, the angle, the distance of parallel planes or axes; for a alone its diameter, \
             length, area, volume and box. Use it instead of computing from the source or judging \
             a picture, for example to check a gap after a change. a and b are part names, \
             construction steps, source lines (plate.datum:42), ids (face:12@3) or points \
             [x, y, z].",
            true,
        ),
        tool::<SectionArgs>(
            "section",
            "Cut with a plane and get the outline",
            "The exact outline a plane cuts out of every part: lines with both ends, circles and \
             arcs with centre and diameter. Use it to check wall thicknesses, depths and what is \
             inside. To show the user the cut, use layout.",
            true,
        ),
        tool::<RenderArgs>(
            "render",
            "Get a picture with a legend",
            "A picture for you, not for the user: every part (or construction step) in one flat, \
             named colour without light or shadow, and a legend that says what each colour is, \
             with source lines and ids for measure. Use it for an overview of an unknown design \
             or to see how parts lie to each other. Sizes and gaps are not to be read off it: \
             use measure, lookup and section.",
            true,
        ),
    ]
}

impl Server {
    /// Run one tool. An `Err` is the sentence that tells the agent what to do instead.
    async fn run(
        &self,
        name: &str,
        args: Map<String, Value>,
        peer: &Peer<RoleServer>,
    ) -> Result<Reply, String> {
        let t = &self.tools;
        match name {
            "open" => t.open(peer, parse(name, args)?).await,
            "show" => {
                let NoArgs {} = parse(name, args)?;
                t.show().await
            }
            "layout" => t.layout(parse(name, args)?).await,
            "inbox" => t.inbox(parse(name, args)?).await,
            "reply" => t.reply(parse(name, args)?).await,
            "user_view" => t.user_view(parse(name, args)?).await,
            "lookup" => t.lookup(parse(name, args)?).await,
            "measure" => t.measure(parse(name, args)?).await,
            "section" => t.section(parse(name, args)?).await,
            "render" => t.render(parse(name, args)?).await,
            _ => {
                let known: Vec<_> = tool_list().into_iter().map(|t| t.name).collect();
                Err(format!(
                    "there is no tool `{name}`. The tools are: {}",
                    known.join(", ")
                ))
            }
        }
    }
}

fn parse<T: DeserializeOwned>(tool: &str, args: Map<String, Value>) -> Result<T, String> {
    serde_json::from_value(Value::Object(args)).map_err(|e| {
        let e = e.to_string();
        // serde names the types of an `untagged` argument only as "any variant".
        let why = if e.contains("did not match any variant") {
            "an argument has the wrong form; see the tool's description of it".to_string()
        } else {
            e
        };
        format!("{tool}: the arguments do not fit: {why}")
    })
}

/// The answer as the client gets it. Claude Code and Codex hand the model the structured part
/// INSTEAD of everything else when there is one. So the text is in both, and a picture comes
/// with its data as a second text.
fn result(reply: Result<Reply, String>) -> CallToolResult {
    let (text, data, failed, pictures) = match reply {
        Ok(r) => (r.text, r.data, r.failed, r.pictures),
        Err(why) => (why, Value::Null, true, Vec::new()),
    };
    let mut content = vec![ContentBlock::text(text.clone())];
    let mut structured = None;
    if !pictures.is_empty() {
        for picture in pictures {
            if !picture.text.is_empty() {
                content.push(ContentBlock::text(picture.text));
            }
            if let Some(png) = picture.png {
                let png = base64::engine::general_purpose::STANDARD.encode(png);
                content.push(ContentBlock::image(png, "image/png"));
            }
        }
        content.push(ContentBlock::text(data.to_string()));
    } else if let Value::Object(mut data) = data {
        data.insert("summary".to_string(), Value::String(text));
        structured = Some(Value::Object(data));
    }
    let mut result = if failed {
        CallToolResult::error(content)
    } else {
        CallToolResult::success(content)
    };
    result.structured_content = structured;
    result
}

impl ServerHandler for Server {
    fn get_info(&self) -> ServerConfig {
        let mut capabilities = ServerCapabilities::builder().enable_tools().build();
        capabilities.experimental = Some(BTreeMap::from([(CAPABILITY.to_string(), Map::new())]));
        ServerConfig::new(capabilities)
            .with_server_info(
                Implementation::new("datum", env!("CARGO_PKG_VERSION"))
                    .with_title("datum CAD viewer"),
            )
            .with_instructions(INSTRUCTIONS)
            .with_protocol_version(ProtocolVersion::LATEST_WITH_INITIALIZE)
    }

    /// Not 2026-07-28: that revision has no way to carry a channel event, and Claude Code asks
    /// for it first and then does not register the server as a channel. Refusing it makes every
    /// client fall back to the handshake.
    fn supported_protocol_versions(&self) -> Cow<'static, [ProtocolVersion]> {
        Cow::Borrowed(ProtocolVersion::known_up_to(
            &ProtocolVersion::LATEST_WITH_INITIALIZE,
        ))
    }

    async fn initialize(
        &self,
        request: InitializeRequestParams,
        context: RequestContext<RoleServer>,
    ) -> Result<InitializeResult, ErrorData> {
        tracing::info!(
            client = %request.client_info.name,
            version = %request.client_info.version,
            protocol = %request.protocol_version,
            "client connected"
        );
        self.tools
            .connected(&request.client_info.name, &request.capabilities);
        context.peer.set_peer_info(request.clone());
        self.negotiate_initialize(&request)
    }

    async fn list_tools(
        &self,
        _request: Option<PaginatedRequestParams>,
        _context: RequestContext<RoleServer>,
    ) -> Result<ListToolsResult, ErrorData> {
        Ok(ListToolsResult::with_all_items(tool_list()))
    }

    async fn call_tool(
        &self,
        request: CallToolRequestParams,
        context: RequestContext<RoleServer>,
    ) -> Result<CallToolResponse, ErrorData> {
        let started = Instant::now();
        let name = request.name.to_string();
        let args = request.arguments.unwrap_or_default();
        let said = Value::Object(args.clone()).to_string();
        // On a task of its own, so that a bug in one call is an answer too and not a client
        // that waits forever.
        let server = Server {
            tools: self.tools.clone(),
        };
        let peer = context.peer.clone();
        let call = name.clone();
        let mut task = tokio::spawn(async move { server.run(&call, args, &peer).await });
        let reply = tokio::select! {
            // First: a caller that is gone must not be handed a message.
            biased;
            _ = context.ct.cancelled() => {
                task.abort();
                return Ok(cancelled(&name));
            }
            done = &mut task => done.unwrap_or_else(|e| {
                tracing::error!(tool = %name, error = %e, "a tool call panicked");
                Err(format!(
                    "internal error in {name}: a bug in datum, not in your call. The viewer still \
                     runs; go on with another tool and tell the user"
                ))
            }),
        };
        // Its messages go with it, unless it was cancelled since: then nobody reads it.
        let Some(reply) = self.tools.hand_over(&context.id, reply) else {
            return Ok(cancelled(&name));
        };
        let seconds = started.elapsed().as_secs_f64();
        match &reply {
            Ok(r) => tracing::info!(tool = %name, args = %said, seconds, failed = r.failed),
            Err(why) => tracing::info!(tool = %name, args = %said, seconds, refused = %why),
        }
        Ok(result(reply).into())
    }

    /// Comes for every cancelled call, also for one that is answered already: the client ignores
    /// an answer that was on its way.
    async fn on_cancelled(
        &self,
        notification: CancelledNotificationParam,
        _context: NotificationContext<RoleServer>,
    ) {
        if let Some(call) = &notification.request_id {
            self.tools.call_cancelled(call).await;
        }
    }
}

/// The protocol library sends nothing for a cancelled call; this is only its end here.
fn cancelled(tool: &str) -> CallToolResponse {
    tracing::info!(%tool, "cancelled by the client");
    CallToolResult::error(vec![ContentBlock::text("cancelled")]).into()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Claude Code cuts both at 4096 characters, and the agent sees only what is before the cut.
    #[test]
    fn nothing_the_agent_reads_is_cut_off() {
        assert!(INSTRUCTIONS.len() < 4096, "{}", INSTRUCTIONS.len());
        for tool in tool_list() {
            let said = tool.description.unwrap_or_default();
            assert!(said.len() < 2048, "{}: {}", tool.name, said.len());
        }
    }

    /// An argument name that does not exist must not be ignored in silence.
    #[test]
    fn a_misspelt_argument_is_refused_with_the_right_names() {
        let args = serde_json::json!({"hidde": ["lid"]});
        let Value::Object(args) = args else {
            unreachable!()
        };
        let why = parse::<LayoutArgs>("layout", args).unwrap_err();
        assert!(why.contains("hidde") && why.contains("`hide`"), "{why}");
    }
}
