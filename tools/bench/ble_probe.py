"""Non-interactive BLE version of navi_console: scan, listen, send commands."""
import asyncio, sys
from bleak import BleakClient, BleakScanner
NAME="NAVI-ESP32"; RX="6e400002-b5a3-f393-e0a9-e50e24dcca9e"; TX="6e400003-b5a3-f393-e0a9-e50e24dcca9e"

async def main():
    print("== scanning 12 s")
    devs = await BleakScanner.discover(timeout=12)
    for d in devs:
        if d.name: print("   seen:", d.address, d.name)
    dev = next((d for d in devs if d.name == NAME), None)
    if not dev: print("== NAVI-ESP32 not found"); return
    async with BleakClient(dev) as c:
        c_buf = bytearray()
        await c.start_notify(TX, lambda _, d: c_buf.extend(d))
        print("== connected, listening 4 s"); await asyncio.sleep(4)
        for cmd in sys.argv[1:]:
            await c.write_gatt_char(RX, (cmd+"\n").encode(), response=True)
            c_buf.extend(b"\n>>> "+cmd.encode()+b"\n"); await asyncio.sleep(3)
        for l in c_buf.decode(errors="replace").splitlines(): print("   ", l)
asyncio.run(main())
