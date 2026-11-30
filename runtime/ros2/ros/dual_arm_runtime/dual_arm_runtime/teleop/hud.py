"""Local HTTP camera HUD; view it from a host browser without an X11 mount."""

from __future__ import annotations

import argparse
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from robot_api_msgs.msg import CameraFrame
from robot_ros_support.qos import EVENT_QOS, SENSOR_QOS
from std_msgs.msg import String


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--namespace", required=True)
    parser.add_argument("--cameras", nargs="+", required=True)
    args = parser.parse_args()
    rclpy.init()
    node = Node("teleop_hud")
    frames, status, lock = {}, {}, threading.Lock()

    def image(name: str, message: CameraFrame) -> None:
        array = np.frombuffer(bytes(message.image.data), dtype=np.uint8).reshape(
            message.image.height, -1
        )
        rgb = array[:, : message.image.width * 3].reshape(
            message.image.height, message.image.width, 3
        )
        okay, jpeg = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        if okay:
            with lock:
                frames[name] = jpeg.tobytes()

    def activity(message: String) -> None:
        with lock:
            status.clear()
            status.update(json.loads(message.data))

    for name in args.cameras:
        node.create_subscription(
            CameraFrame,
            f"{args.namespace.rstrip('/')}/cameras/{name}/frame",
            lambda msg, camera=name: image(camera, msg),
            SENSOR_QOS,
        )
    node.create_subscription(String, "/runtime/teleop_state", activity, EVENT_QOS)

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            with lock:
                if self.path == "/status":
                    payload, content_type = json.dumps(status).encode(), "application/json"
                elif self.path.startswith("/camera/"):
                    payload = frames.get(self.path.split("?", 1)[0].removeprefix("/camera/"))
                    content_type = "image/jpeg"
                    if payload is None:
                        self.send_error(503)
                        return
                else:
                    cameras = "".join(
                        f"<figure><figcaption>{name}</figcaption>"
                        f'<img data-camera="{name}"></figure>'
                        for name in args.cameras
                    )
                    payload = (
                        "<!doctype html><meta charset=utf-8><title>Teleop HUD</title>"
                        "<style>body{background:#111;color:#eee;font:18px sans-serif}"
                        "main{display:flex}"
                        "figure{margin:8px;flex:1}img{width:100%}pre{white-space:pre-wrap}</style>"
                        f"<main>{cameras}</main><pre id=status>等待输入与相机</pre>"
                        "<script>setInterval(async()=>{document.querySelectorAll('img').forEach(i=>"
                        "i.src='/camera/'+i.dataset.camera+'?t='+Date.now());"
                        "document.querySelector('#status').textContent=JSON.stringify(await(await "
                        "fetch('/status')).json(),null,2)},200)</script>"
                    ).encode()
                    content_type = "text/html; charset=utf-8"
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def log_message(self, _format: str, *args: object) -> None:
            pass

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
