#!/bin/sh
# Stands in for `datum` in the tests of the viewer server (src/serve/tests/): speaks the
# protocol of src/display/protocol.rs and does what the test wrote beside the design.
#
#   fake_datum.sh __display-build <design> --out <dir> …   runs <design's folder>/build.sh
#   fake_datum.sh __display-query <dir>                    runs <design's folder>/query.sh
#   fake_datum.sh __display-render <dir> --out <png> --legend <json>
#                                                          runs <design's folder>/render.sh
#
# The scripts may use:
here=   # the design's folder
out=    # the build's output folder
png= legend=    # the picture's files

# Wait at pause point $1 until the test lets go. The test sees that we arrived.
meet() { read -r _ < "$here/$1"; }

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
