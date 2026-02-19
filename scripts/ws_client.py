import asyncio
import json
import os
import time
import websockets

WS_URL = os.getenv('WS_URL', 'ws://localhost:8080/control?token=demo')
SESSION_ID = os.getenv('SESSION_ID', 'demo-session')
TOKEN = os.getenv('TOKEN', 'Bearer demo')

async def main():
    # Note: when using query param token, headers are optional in this demo.
    headers = {
        'Authorization': TOKEN,
        'X-Session-Id': SESSION_ID,
    }

    async with websockets.connect(WS_URL, extra_headers=headers) as ws:
        print('Connected')
        await ws.send(json.dumps({ 'type': 'SET_OPERATOR_STATE', 'sessionId': SESSION_ID, 'state': 'ENGAGED', 'timestamp': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()) }))

        seq = 0
        start = time.time()
        while time.time() - start < 10:
            seq += 1
            msg = {
                'type': 'CONTROL_INPUT','sessionId': SESSION_ID,'seq': seq,'timestamp': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
                'inputs': {'steeringPercent': 0,'accelerationPercent': 10,'brakePercent': 0}
            }
            await ws.send(json.dumps(msg))
            try:
                rx = await asyncio.wait_for(ws.recv(), timeout=1.0)
                print('RX', rx)
            except asyncio.TimeoutError:
                print('No ACK (possibly dropped by SIM_PACKET_LOSS)')
            await asyncio.sleep(1/30)

        await ws.send(json.dumps({ 'type': 'SET_OPERATOR_STATE', 'sessionId': SESSION_ID, 'state': 'DISENGAGED', 'timestamp': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()) }))

if __name__ == '__main__':
    asyncio.run(main())
