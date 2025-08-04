import paho.mqtt.client as mqtt

def on_connect(client, userdata, flags, rc):
    print("Connected:", rc)
    client.subscribe("/test/topic")

def on_message(client, userdata, msg):
    print(f"Message received: {msg.topic} => {msg.payload}")

client = mqtt.Client()
client.on_connect = on_connect
client.on_message = on_message

client.connect("localhost", 1883, 60)
client.loop_start()

import time
while True:
    time.sleep(1)

