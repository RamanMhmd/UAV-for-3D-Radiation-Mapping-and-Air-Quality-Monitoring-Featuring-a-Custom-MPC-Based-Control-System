import asyncio
import websockets
import json
import os
from datetime import datetime

DATA_FILE = "flight_data.json"

# المخزن الرئيسي للبيانات
flight_data = []

# قائمة العملاء المتصلين (صفحات الويب والـ ESP)
connected_clients = set()

# 1. تحميل البيانات القديمة عند بدء التشغيل
if os.path.exists(DATA_FILE):
    try:
        with open(DATA_FILE, 'r') as f:
            flight_data = json.load(f)
        print(f"[*] Loaded {len(flight_data)} existing points from {DATA_FILE}")
    except json.JSONDecodeError:
        print("[!] Existing file is corrupted. Starting fresh.")


def save_data():
    """حفظ المصفوفة بأكملها (القديم + الجديد) في ملف JSON"""
    with open(DATA_FILE, 'w') as f:
        json.dump(flight_data, f, indent=4)


async def handler(websocket):
    # إضافة العميل الجديد إلى القائمة
    connected_clients.add(websocket)
    client_ip = websocket.remote_address[0]
    print(f"[+] New client connected: {client_ip}. Total clients: {len(connected_clients)}")

    # 2. إرسال التاريخ الكامل للعميل الجديد فوراً (إذا كان هناك بيانات قديمة)
    if len(flight_data) > 0:
        try:
            history_packet = {
                "type": "history",
                "data": flight_data
            }
            await websocket.send(json.dumps(history_packet))
            print(f"[*] Sent {len(flight_data)} history points to {client_ip}")
        except Exception as e:
            print(f"[!] Error sending history: {e}")

    try:
        async for message in websocket:
            try:
                # 3. استقبال نقطة جديدة من الـ ESP
                data = json.loads(message)
                data['timestamp'] = datetime.now().isoformat()

                # إضافة النقطة وحفظها
                flight_data.append(data)
                save_data()

                print(f"[+] Saved point #{len(flight_data)} | CPM: {data.get('cpm', 0)}")

                # 4. بث النقطة الجديدة لكل العملاء الآخرين (صفحات الويب)
                broadcast_packet = {
                    "type": "new_point",
                    "data": data
                }
                packet_json = json.dumps(broadcast_packet)

                for client in connected_clients:
                    if client != websocket:  # لا ترسل للشخص الذي أرسل البيانات (الـ ESP)
                        try:
                            await client.send(packet_json)
                        except:
                            pass  # تجاهل إذا كان العميل قد أغلق الصفحة

            except json.JSONDecodeError:
                print(f"[!] Received invalid JSON: {message}")

    except websockets.exceptions.ConnectionClosed:
        print(f"[-] Client disconnected: {client_ip}")
    finally:
        # إزالة العميل من القائمة عند قطع الاتصال
        connected_clients.remove(websocket)


async def main():
    print(">>> WebSocket Server started on ws://0.0.0.0:8080")
    print(f">>> Data file: {os.path.abspath(DATA_FILE)}")
    print("Waiting for clients...")
    async with websockets.serve(handler, "0.0.0.0", 8080):
        await asyncio.Future()


asyncio.run(main())