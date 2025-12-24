#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 + Nav2 (BasicNavigator) 이동 서버

- POST /move        : {"x":float, "y":float, "area":"B", "mid":int}
                      → goToPose 시작, 완료되면 라즈베리파이에 도착 알림(/api/arrived?area=..&mid=..)
- POST /cancel      : 현재 이동 취소
- GET  /state       : {"ok":True, "complete":bool}  # 라즈베리파이 폴백 워치독용

라즈베리파이(TNTfinal.py)와의 계약:
- 라즈베리파이에서 이 서버로 /move 호출 시 "mid"를 반드시 같이 보냄
- 이 서버는 이동 완료 후 /api/arrived 로 area, mid를 그대로 전달
- 라즈베리파이가 /state를 폴링(워치독)해서 콜백 유실 대비
"""

'''from flask import Flask, request, jsonify
import threading, time, requests
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator

# ===== 환경 =====
RASPBERRY_IP = "10.117.192.114"   # ← 라즈베리파이 IP로 교체!
PI_ARRIVED_URL = f"http://{RASPBERRY_IP}:5000/api/arrived"

# ===== Flask =====
app = Flask(__name__)

# ===== ROS =====
navigator = None

# ===== HTTP 재시도 세션 =====
_sess = requests.Session()

def http_get_with_retry(url, params=None,
                        connect=2.0, read=15.0,    # 읽기 타임아웃 ↑
                        retries=6, backoff=0.9):   # 재시도/백오프 ↑
    """
    GET + 재시도. (connect, read) 타임아웃 튜플 사용
    """
    for i in range(retries + 1):
        try:
            r = _sess.get(url, params=params, timeout=(connect, read))
            return r
        except (requests.ConnectionError, requests.ReadTimeout) as e:
            if i == retries:
                raise
            time.sleep(backoff * (i + 1))

def notify_arrived(area: str, mid: int):
    """
    도착 알림을 라즈베리파이에 전달. 실패 시 None, 성공 시 status_code 반환
    """
    try:
        r = http_get_with_retry(PI_ARRIVED_URL, params={"area": area, "mid": mid})
        app.logger.info(f"[notify] arrived area={area} mid={mid} -> {r.status_code}")
        return r.status_code
    except Exception as e:
        app.logger.error(f"[notify] arrived failed after retries: {e}")
        return None

def init_ros():
    global navigator
    rclpy.init()
    navigator = BasicNavigator()

# ====== API ======

@app.route("/move", methods=["POST"])
def move():
    """
    본문 JSON:
      x: float
      y: float
      area: "A"|"B"|"C"|"D"
      mid: int  (라즈베리파이 미션ID)
    """
    global navigator
    data = request.get_json(force=True)
    x = float(data.get("x", 0.0))
    y = float(data.get("y", 0.0))
    area = str(data.get("area", "A")).strip().upper()
    mid = int(data.get("mid", 0))

    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.w = 1.0   # 전방향 (필요 시 yaw→quat로 교체 가능)

    app.logger.info(f"[ROS] goToPose area={area} mid={mid} x={x:.3f} y={y:.3f}")
    navigator.goToPose(pose)

    def _wait_and_notify():
        try:
            while not navigator.isTaskComplete():
                time.sleep(0.5)
            # 완료 감지 → 도착 알림
            notify_arrived(area, mid)
        except Exception as e:
            app.logger.error(f"[ROS] wait failed: {e}")

    threading.Thread(target=_wait_and_notify, daemon=True).start()
    return jsonify({"ok": True, "message": f"Moving to {area} mid={mid} ({x},{y})"})

@app.route("/cancel", methods=["POST"])
def cancel():
    """
    현재 진행 중인 목표 취소
    """
    global navigator
    try:
        navigator.cancelTask()
        app.logger.info("[ROS] cancelTask called")
        return jsonify({"ok": True})
    except Exception as e:
        app.logger.error(f"[ROS] cancel failed: {e}")
        return jsonify({"ok": False, "error": str(e)}), 500

@app.route("/state")
def state():
    """
    라즈베리파이가 폴백으로 도착 완료 여부를 폴링하기 위한 엔드포인트
    """
    global navigator
    try:
        done = bool(navigator.isTaskComplete())
        return {"ok": True, "complete": done}
    except Exception as e:
        return {"ok": False, "error": str(e)}, 500

# ====== 엔트리 ======
if __name__ == "__main__":
    init_ros()
    # 동시 다중 요청 안전하게 처리하려면 threaded=True 권장
    app.run(host="0.0.0.0", port=8000, threaded=True)'''

#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''from flask import Flask, request, jsonify
import threading, time, requests

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator

app = Flask(__name__)

RASPBERRY_IP = "10.117.192.114"   # ← 라즈베리파이 IP로 맞춰주세요
navigator = None
_session = requests.Session()

def init_ros():
    global navigator
    rclpy.init()
    navigator = BasicNavigator()

def make_pose(x,y):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.w = 1.0
    return pose

@app.route("/move", methods=["POST"])
def move():
    data = request.get_json(force=True)
    x = float(data["x"]); y = float(data["y"])
    area = str(data.get("area","A")).strip().upper()
    mid  = int(data.get("mid", 0))

    navigator.goToPose(make_pose(x,y))

    def wait_and_notify():
        try:
            while not navigator.isTaskComplete():
                time.sleep(0.5)
            try:
                _session.get(f"http://{RASPBERRY_IP}:5000/api/arrived",
                             params={"area":area,"mid":mid},
                             timeout=(2.0, 5.0))
            except Exception as e:
                print("[notify] failed:", e)
        except Exception as e:
            print("[wait_and_notify] err:", e)

    threading.Thread(target=wait_and_notify, daemon=True).start()
    return jsonify({"ok": True, "message": f"moving {area}", "mid": mid})

@app.route("/cancel", methods=["POST"])
def cancel():
    try:
        navigator.cancelTask()
        return jsonify({"ok": True})
    except Exception as e:
        return jsonify({"ok": False, "error": str(e)}), 500

# (선택) 백업 상태 조회: RPi가 쓸 수도 있음
@app.route("/state")
def state():
    try:
        complete = navigator.isTaskComplete()
        return jsonify({"ok": True, "complete": bool(complete)})
    except Exception as e:
        return jsonify({"ok": False, "error": str(e)}), 500

if __name__ == "__main__":
    init_ros()
    app.run(host="0.0.0.0", port=8000, threaded=True)'''

#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from flask import Flask, request, jsonify
import threading, time, requests

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator

app = Flask(__name__)

RASPBERRY_IP = "xx.xx.xxx.xxx"   # ← 라즈베리파이 IP 보안상의 이유로 임의로 x를 넣었음. 실사용 시 이 부분에 라즈베리파이 IP를 넣을 것.
navigator = None
_session = requests.Session()

def init_ros():
    global navigator
    rclpy.init()
    navigator = BasicNavigator()

def make_pose(x, y):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.w = 1.0
    return pose

@app.route("/move", methods=["POST"])
def move():
    data = request.get_json(force=True)
    x = float(data["x"]); y = float(data["y"])
    area = str(data.get("area", "A")).strip().upper()
    mid  = int(data.get("mid", 0))

    navigator.goToPose(make_pose(x, y))

    def wait_and_notify():
        try:
            while not navigator.isTaskComplete():
                time.sleep(0.5)
            try:
                _session.get(f"http://{RASPBERRY_IP}:5000/api/arrived",
                             params={"area": area, "mid": mid},
                             timeout=(2.0, 5.0))
            except Exception as e:
                print("[notify] failed:", e)
        except Exception as e:
            print("[wait_and_notify] err:", e)

    threading.Thread(target=wait_and_notify, daemon=True).start()
    return jsonify({"ok": True, "message": f"moving {area}", "mid": mid})

@app.route("/cancel", methods=["POST"])
def cancel():
    try:
        navigator.cancelTask()
        return jsonify({"ok": True})
    except Exception as e:
        return jsonify({"ok": False, "error": str(e)}), 500

@app.route("/state")
def state():
    try:
        complete = navigator.isTaskComplete()
        return jsonify({"ok": True, "complete": bool(complete)})
    except Exception as e:
        return jsonify({"ok": False, "error": str(e)}), 500

if __name__ == "__main__":
    init_ros()
    app.run(host="0.0.0.0", port=8000, threaded=True)

