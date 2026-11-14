"""Small same-origin WebSocket UI. Mutations never use GET endpoints."""
import asyncio
import contextlib
import re
from pathlib import Path
from urllib.parse import urlsplit

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse


def create_app(hub, web_dir):
    app = FastAPI(title='Robot feedback', docs_url=None, redoc_url=None)
    web_dir = Path(web_dir)

    @app.get('/')
    async def index():
        return FileResponse(web_dir / 'index.html', headers={'Cache-Control': 'no-store'})

    @app.get('/health')
    async def health():
        return {'ok': True, 'audio_client_connected': bool(hub.owner),
                'speaking': hub.speaking, **hub.synth.health()}

    @app.get('/audio/{filename}')
    async def audio(filename: str):
        if not re.fullmatch(r'[0-9a-f]{64}\.wav', filename):
            raise HTTPException(404)
        path = hub.synth.cache_dir / filename
        if not path.is_file():
            raise HTTPException(404)
        return FileResponse(path, media_type='audio/wav',
                            headers={'Cache-Control': 'private, max-age=3600'})

    @app.websocket('/ws')
    async def websocket(ws: WebSocket):
        origin = ws.headers.get('origin')
        if origin and urlsplit(origin).netloc != ws.headers.get('host'):
            await ws.close(code=1008)
            return
        await ws.accept()
        client = await hub.connect()

        async def sender():
            while True:
                packet = await client.queue.get()
                if packet.get('type') == 'disconnect':
                    await ws.close(code=1013)
                    return
                await asyncio.wait_for(ws.send_json(packet), 2.0)

        send_task = asyncio.create_task(sender())
        requests = set()
        receive = None
        try:
            while True:
                receive = asyncio.create_task(ws.receive_json())
                done, _ = await asyncio.wait([receive, send_task], return_when=asyncio.FIRST_COMPLETED)
                if send_task in done:
                    receive.cancel()
                    with contextlib.suppress(asyncio.CancelledError):
                        await receive
                    break
                data = receive.result()
                if isinstance(data, dict) and data.get('type') in ('control', 'text'):
                    urgent = data.get('command') == 'stop'
                    if len(requests) >= 8 and not urgent:
                        hub._emit(client.client_id, {'type': 'notice', 'text': 'Зачекайте відповідь на попередню команду.'})
                    else:
                        task = asyncio.create_task(hub.message(client.client_id, data))
                        requests.add(task)
                        task.add_done_callback(requests.discard)
                else:
                    await hub.message(client.client_id, data)
        except (WebSocketDisconnect, ValueError, RuntimeError):
            pass
        finally:
            if receive is not None and not receive.done():
                receive.cancel()
            for task in requests:
                task.cancel()
            await asyncio.gather(*requests, return_exceptions=True)
            send_task.cancel()
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await send_task
            await hub.disconnect(client.client_id)

    return app
