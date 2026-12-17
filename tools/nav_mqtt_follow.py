"""Stream the robot's MQTT status topic as JSON lines over the existing SSH session."""
import json
import subprocess
import sys
import time
import uuid


def ros_parameters():
    result = subprocess.check_output(
        ["ros2", "param", "dump", "/mqtt"],
        stderr=subprocess.DEVNULL,
        text=True,
        timeout=8,
    )
    import yaml

    dumped = yaml.safe_load(result)
    return dumped["/mqtt"]["ros__parameters"]


def main():
    print(json.dumps({"event": "starting"}), flush=True)
    import paho.mqtt.client as mqtt

    parameters = ros_parameters()
    broker = str(parameters["broker"])
    port = int(parameters["port"])
    username = str(parameters["user"])
    password = str(parameters["password"])
    topic = str(parameters["topic_status"])
    print(json.dumps({"event": "configuration_loaded"}), flush=True)
    client = mqtt.Client(
        callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
        client_id=f"nav-preview-{uuid.uuid4().hex[:12]}",
    )
    client.username_pw_set(username, password)

    def emit(event, **values):
        print(json.dumps({"event": event, **values}, ensure_ascii=False), flush=True)

    def on_connect(client, userdata, flags, reason_code, properties):
        emit("connection", connected=reason_code == mqtt.MQTT_ERR_SUCCESS,
             reason=str(reason_code))
        if reason_code == mqtt.MQTT_ERR_SUCCESS:
            result, _ = client.subscribe(topic, qos=1)
            emit("subscription", accepted=result == mqtt.MQTT_ERR_SUCCESS)

    def on_disconnect(client, userdata, disconnect_flags, reason_code, properties):
        emit("connection", connected=False, reason=str(reason_code))

    def on_message(client, userdata, message):
        try:
            payload = message.payload.decode("utf-8")
            json.loads(payload)
        except (UnicodeDecodeError, json.JSONDecodeError):
            return
        emit("message", payload=payload, received_at=time.time())

    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message
    client.connect(broker, port, keepalive=30)
    client.loop_forever()


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(f"MQTT live stream stopped: {type(error).__name__}", file=sys.stderr, flush=True)
        raise
