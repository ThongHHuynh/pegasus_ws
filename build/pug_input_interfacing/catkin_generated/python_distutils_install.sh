#!/bin/sh

if [ -n "$DESTDIR" ] ; then
    case $DESTDIR in
        /*) # ok
            ;;
        *)
            /bin/echo "DESTDIR argument must be absolute... "
            /bin/echo "otherwise python's distutils will bork things."
            exit 1
    esac
fi

echo_and_run() { echo "+ $@" ; "$@" ; }

echo_and_run cd "/home/marslab/pegasus_ws/src/pug_input_interfacing"

# ensure that Python install destination exists
echo_and_run mkdir -p "$DESTDIR/home/marslab/pegasus_ws/install/lib/python3/dist-packages"

# Note that PYTHONPATH is pulled from the environment to support installing
# into one location when some dependencies were installed in another
# location, #123.
echo_and_run /usr/bin/env \
    PYTHONPATH="/home/marslab/pegasus_ws/install/lib/python3/dist-packages:/home/marslab/pegasus_ws/build/pug_input_interfacing/lib/python3/dist-packages:$PYTHONPATH" \
    CATKIN_BINARY_DIR="/home/marslab/pegasus_ws/build/pug_input_interfacing" \
    "/usr/bin/python3" \
    "/home/marslab/pegasus_ws/src/pug_input_interfacing/setup.py" \
     \
    build --build-base "/home/marslab/pegasus_ws/build/pug_input_interfacing" \
    install \
    --root="${DESTDIR-/}" \
    --install-layout=deb --prefix="/home/marslab/pegasus_ws/install" --install-scripts="/home/marslab/pegasus_ws/install/bin"
