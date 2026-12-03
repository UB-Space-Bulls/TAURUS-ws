"""Small rclpy helpers shared by this package's executables."""

import rclpy


def shutdown_quietly() -> None:
    """
    rclpy.try_shutdown() that tolerates the context already being shut down.

    On Ctrl+C / `ros2 launch` shutdown, rclpy's own SIGINT handler can shut the
    context down between try_shutdown's "is it still up?" check and its
    shutdown call, which raises RCLError and prints a scary traceback for a
    perfectly normal exit (seen on Jazzy).
    """
    try:
        rclpy.try_shutdown()
    except Exception:  # the RCLError type lives in a private rclpy module
        pass
