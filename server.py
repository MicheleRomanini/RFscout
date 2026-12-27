import http.server
import os
import socket
import ssl
import sys

os.chdir(os.path.dirname(os.path.abspath(__file__)))

port = int(sys.argv[1]) if len(sys.argv) > 1 else 8443

try:
    httpd = http.server.ThreadingHTTPServer(
        ("0.0.0.0", port), http.server.SimpleHTTPRequestHandler
    )
except OSError as error:
    sys.exit(f"Cannot listen on port {port}: {error} (is another server.py still running?)")

context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
context.load_cert_chain(certfile="cert.pem", keyfile="key.pem")
httpd.socket = context.wrap_socket(httpd.socket, server_side=True)

print(f"HTTPS server running on https://0.0.0.0:{port}", flush=True)
addresses = {info[4][0] for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)}
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
    try:
        probe.connect(("192.0.2.1", 80))
        addresses.add(probe.getsockname()[0])
    except OSError:
        pass
for address in sorted(a for a in addresses if not a.startswith("127.")):
    print(f"  https://{address}:{port}/", flush=True)
httpd.serve_forever()
