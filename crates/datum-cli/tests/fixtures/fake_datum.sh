#!/bin/sh
# Stands in for `datum` in the tests of the viewer server (src/serve/tests/): speaks the
# protocol of src/display/protocol.rs and does what the test wrote beside the design.
#
#   fake_datum.sh __display-build <design> --out <dir> …   runs <design's folder>/build.sh
#   fake_datum.sh __display-query <dir>                    runs <design's folder>/query.sh
#   fake_datum.sh __display-mounting <dir>                 runs <design's folder>/mounting.sh
#   fake_datum.sh __display-render <dir> --out <png> --legend <json>
#                                                          runs <design's folder>/render.sh
#
# The scripts may use:
here=   # the design's folder
out=    # the build's output folder
png= legend=    # the picture's files

# Wait at pause point $1 until the test lets go. The test sees that we arrived. Only a line lets
# go: a process that another test starts holds the test's end, too, until it runs its own program,
# and when that closes without a line, the pipe is only at its end.
meet() {
    until read -r _ < "$here/$1"; do
        [ -p "$here/$1" ] || return
    done
}

# A good build: what the test put beside the design.
good() { cp "$here/scene.bin" "$here/summary.json" "$out/"; }

# Answer every question with a distance that is this process's id.
answer() {
    while read -r line; do
        request=$(echo "$line" | sed 's/^{"request":\([0-9]*\),.*/\1/')
        [ "$#" -eq 0 ] || "$@"
        echo "{\"request\":$request,\"missing\":[],\"result\":{\"Ok\":{\"answer\":\"measure\",\"distance\":$$}}}"
    done
}

# Answer the question for the mounting: an assembly at node 0 without an order, because of $1.
mounted() {
    read -r _
    echo "{\"request\":1,\"missing\":[],\"result\":{\"Ok\":{\"answer\":\"mounting\",\"nodes\":3,\"assemblies\":[{\"assembly\":0,\"no_order\":{\"why\":\"$1\",\"stuck\":[2]},\"ways\":[],\"group_ways\":[],\"homes\":[],\"steps\":[],\"checked\":[],\"not_checked\":[]}]}}}"
}

case "$1" in
__display-build)
    here=$(dirname "$2")
    out=$4
    echo "$here" > "$out/here"
    echo "$*" >> "$here/calls"
    echo "$$" > "$here/build.pid"
    . "$here/build.sh"
    ;;
__display-query)
    out=$2
    read -r here < "$out/here"
    echo "$$" >> "$here/query.pids"
    . "$here/query.sh"
    ;;
__display-mounting)
    out=$2
    read -r here < "$out/here"
    echo "$$" >> "$here/mounting.pids"
    . "$here/mounting.sh"
    ;;
__display-render)
    out=$2 png=$4 legend=$6
    read -r here < "$out/here"
    cat > "$here/spec.json"
    echo "$$" > "$here/render.pid"
    . "$here/render.sh"
    ;;
*)
    echo "fake datum: unknown command $1" >&2
    exit 2
    ;;
esac
