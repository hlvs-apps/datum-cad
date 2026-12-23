//! Pictures of the app, to look at. They claim nothing.
//!
//! ```sh
//! DATUM_VIEW_SHOTS=target/shots cargo test -p datum-view shots -- --ignored
//! ```

use super::fakes::done;
use super::*;

pub fn shoot(rig: &mut Rig, name: &str) {
    let dir = std::env::var_os("DATUM_VIEW_SHOTS").expect("the folder to write to");
    let image = rig.h.render().expect("a renderer");
    std::fs::create_dir_all(&dir).unwrap();
    image
        .save(std::path::Path::new(&dir).join(format!("{name}.png")))
        .unwrap();
}

#[test]
#[ignore = "draws pictures for people"]
fn shots() {
    let mut server = FakeServer::with(demo::scene(12));
    server.messages = messaging::conversation();
    let mut rig = Rig::sized(server, [1440.0, 900.0], egui::Theme::Light);
    rig.hit("bore_hole", 2, "");
    shoot(&mut rig, "ready");

    let mut server = FakeServer::with(demo::scene(12));
    server.messages = messaging::conversation();
    server.agent = AgentLink::NotListening;
    let mut rig = Rig::new(server);
    rig.hit("bore_hole", 2, "");
    rig.hit("2102_leg", 1, "shift");
    rig.type_message("Move this hole so it aligns with that leg");
    shoot(&mut rig, "selected");
    rig.server.get().rebuilt(demo::scene(13));
    rig.settle();
    shoot(&mut rig, "rebuilt");

    for theme in [egui::Theme::Dark, egui::Theme::Light] {
        let mut rig = Rig::sized(FakeServer::with(demo::scene(12)), [1280.0, 800.0], theme);
        measuring::things(&mut rig);
        rig.hit("bore_hole", 0, "");
        rig.hit("bore_hole", 2, "");
        measuring::answer(&mut rig);
        rig.hit("2102_leg", 0, "");
        rig.click("Section");
        shoot(&mut rig, &format!("measure_{theme:?}"));
    }

    let mut rig = Rig::new(FakeServer::state(states::rejected(), Some(demo::scene(12))));
    shoot(&mut rig, "rejected");
    let mut rig = Rig::new(FakeServer::state(states::crashed(), None));
    shoot(&mut rig, "crashed");
    let mut rig = Rig::new(FakeServer::state(states::running(), None));
    shoot(&mut rig, "first_build");
    let mut rig = Rig::new(FakeServer::idle());
    shoot(&mut rig, "idle");

    for theme in [egui::Theme::Dark, egui::Theme::Light] {
        let mut server = FakeServer::with(demo::scene(12));
        server.params = Some(parameters::params());
        let mut rig = Rig::sized(server, [1280.0, 800.0], theme);
        rig.click("Parameters (1 set)");
        rig.hit("bore_hole", 1, "alt");
        shoot(&mut rig, &format!("params_{theme:?}"));
    }

    let mut rig = Rig::sized(
        FakeServer::with(demo::scene(12)),
        [760.0, 620.0],
        egui::Theme::Light,
    );
    rig.hit("M6x20_ISO4762", 0, "");
    rig.click("Show the details");
    rig.server.get().status(done(12));
    rig.server.get().down = true;
    rig.server.get().hang_up();
    rig.settle();
    shoot(&mut rig, "narrow_lost");

    let mut server = FakeServer::with(demo::scene(12));
    server.params = Some(parameters::params());
    server.agent = AgentLink::Absent;
    let mut rig = Rig::new(server);
    shoot(&mut rig, "configure");

    mounting::shots_of_the_cards();
}

/// A phone and a tablet, held both ways.
#[test]
#[ignore = "draws pictures for people"]
fn shots_of_touch_screens() {
    for (name, size) in [
        ("upright", [390.0, 760.0]),
        ("small", [360.0, 600.0]),
        ("sideways", [844.0, 390.0]),
        ("tablet", [820.0, 1100.0]),
    ] {
        let fresh = || {
            let mut server = FakeServer::with(demo::scene(12));
            server.messages = messaging::conversation();
            server.params = Some(parameters::params());
            Rig::touched(server, size, egui::Theme::Light)
        };
        let mut rig = fresh();
        shoot(&mut rig, &format!("{name}_ready"));
        rig.hit("bore_hole", 2, "");
        shoot(&mut rig, &format!("{name}_selected"));
        rig.click("Show the details");
        shoot(&mut rig, &format!("{name}_details"));
        rig.click("Show the parts");
        shoot(&mut rig, &format!("{name}_parts"));
        rig.click("Parameters (1 set)");
        shoot(&mut rig, &format!("{name}_params"));

        let mut rig = fresh();
        rig.click("Section");
        rig.click("View ▾");
        shoot(&mut rig, &format!("{name}_section_menu"));
        let mut rig = fresh();
        rig.click("Measure");
        rig.hit("bore_hole", 0, "");
        rig.hit("bore_hole", 2, "");
        shoot(&mut rig, &format!("{name}_measure"));
        if size[0] < 600.0 {
            let mut rig = fresh();
            rig.hit("bore_hole", 2, "");
            rig.hit("2102_leg", 1, "shift");
            rig.hit("2101_kopf", 0, "shift");
            shoot(&mut rig, &format!("{name}_about_many"));
            let mut rig = fresh();
            rig.click("More");
            shoot(&mut rig, &format!("{name}_more"));
            rig.click("Model only");
            shoot(&mut rig, &format!("{name}_only"));
            rig.click("Show the parts");
            shoot(&mut rig, &format!("{name}_only_parts"));
        }
        let server = FakeServer::state(states::rejected(), Some(demo::scene(12)));
        let mut rig = Rig::touched(server, size, egui::Theme::Dark);
        rig.server.get().down = true;
        rig.server.get().hang_up();
        rig.settle();
        shoot(&mut rig, &format!("{name}_rejected_lost"));
    }
}

/// The parameters of a whole design: changed, sent, built slowly, failed, many of them.
#[test]
#[ignore = "draws pictures for people"]
fn shots_of_parameters() {
    let server = || {
        let mut server = FakeServer::with(demo::scene(12));
        server.params = Some(parameters::machine());
        server.build.tried = parameters::machine()
            .rows
            .into_iter()
            .filter_map(|r| {
                Some(ParamChange {
                    from: r.own.map(|v| format!("{v}{}", r.unit)),
                    to: r.pin?,
                    name: r.name,
                    source: r.source,
                    formula: r.formula,
                })
            })
            .collect();
        server
    };
    for theme in [egui::Theme::Dark, egui::Theme::Light] {
        let mut rig = Rig::sized(server(), [1280.0, 800.0], theme);
        rig.click("Parameters (2 set)");
        shoot(&mut rig, &format!("design_{theme:?}"));
        rig.click("Send to agent");
        shoot(&mut rig, &format!("design_{theme:?}_sent"));
        rig.server.get().tuning();
        rig.settle();
        shoot(&mut rig, &format!("design_{theme:?}_building"));
        rig.server.get().failed();
        rig.settle();
        shoot(&mut rig, &format!("design_{theme:?}_failed"));

        for (name, size) in [("upright", [390.0, 760.0]), ("sideways", [844.0, 390.0])] {
            let mut rig = Rig::touched(server(), size, theme);
            rig.click("Show the parts");
            rig.click("Parameters (2 set)");
            shoot(&mut rig, &format!("design_{name}_{theme:?}"));
            rig.click("Send to agent");
            shoot(&mut rig, &format!("design_{name}_{theme:?}_sent"));
        }
    }
    let mut server = server();
    server.params = Some(parameters::grouped(40));
    let mut rig = Rig::sized(server, [1280.0, 800.0], egui::Theme::Light);
    rig.click("Parameters");
    shoot(&mut rig, "design_many");
}
