import asyncio
import websockets

async def main():
    async with websockets.connect("ws://127.0.0.1:8765") as ws:
        await ws.send('{"cmd":"start"}')
        print("Sent start. Press Ctrl+C to stop.")
        async for msg in ws:
            print(msg)

asyncio.run(main())