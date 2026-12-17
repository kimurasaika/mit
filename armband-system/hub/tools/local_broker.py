#!/usr/bin/env python3
"""Tiny local MQTT broker for testing (amqtt, MIT licence). Needs: pip install -r requirements.txt

  python tools/local_broker.py                         # 0.0.0.0:1883, boards on the LAN can connect
  python tools/local_broker.py --bind 127.0.0.1 --port 18830

Anonymous access, no TLS: use it only on your own test network. For a long-running or
shared setup, Mosquitto (EPL-2.0) is the usual choice: see docs/HUB.md.
"""
import argparse
import asyncio
import logging
import sys


def main():
    p = argparse.ArgumentParser(description="local MQTT broker (amqtt) for SafeDor tests")
    p.add_argument("--bind", default="0.0.0.0")
    p.add_argument("--port", type=int, default=1883)
    p.add_argument("--verbose", action="store_true")
    a = p.parse_args()
    try:
        from amqtt.broker import Broker
    except ImportError:
        print("needs amqtt: pip install -r requirements.txt", file=sys.stderr)
        return 2
    logging.basicConfig(level=logging.INFO if a.verbose else logging.WARNING, format="%(asctime)s %(message)s")
    config = {
        "listeners": {"default": {"type": "tcp", "bind": "%s:%d" % (a.bind, a.port)}},
        "plugins": {"amqtt.plugins.authentication.AnonymousAuthPlugin": {"allow_anonymous": True}},
    }

    async def run():
        broker = Broker(config)
        await broker.start()
        print("MQTT broker listening on %s:%d (Ctrl+C to stop)" % (a.bind, a.port), flush=True)
        try:
            await asyncio.Event().wait()
        finally:
            await broker.shutdown()

    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
