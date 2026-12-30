import sys
import webbrowser
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

handler = partial(SimpleHTTPRequestHandler, directory=sys.argv[2])
with ThreadingHTTPServer(("127.0.0.1", int(sys.argv[1])), handler) as server:
    url = f"http://127.0.0.1:{server.server_port}/"
    print(f"Copper Racing at {url} (Ctrl+C to stop)", flush=True)
    webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
