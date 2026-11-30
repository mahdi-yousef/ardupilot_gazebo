#!/usr/bin/env python3
"""Local presentation launcher. Run in a WSL terminal during the presentation."""
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
import secrets
import subprocess

HOME = Path.home()
HOST = "127.0.0.1:48732"
APPS = {
    "/rls": ("RLS Live", HOME/"ardupilot/RLS_Live"),
    "/lift": ("Tarot LiftDrag calibration", HOME/"ardupilot_gazebo/scripts/tarot_liftdrag.py"),
    "/torque": ("Tarot torque comparison", HOME/"ardupilot_gazebo/tarot_telemetry/torque_compare.py"),
}
TOKEN = secrets.token_urlsafe(32)
processes = {}

class Launcher(BaseHTTPRequestHandler):
    def valid(self):
        if self.headers.get("Host") != HOST or self.path not in APPS:
            self.send_error(404)
            return False
        return True

    def page(self, message):
        label = APPS[self.path][0]
        html = f"""<!doctype html><meta charset=utf-8><title>{label}</title>
<style>body{{font:20px system-ui;max-width:34em;margin:12vh auto;padding:1em;color:#153c42}}button{{font:inherit;padding:.55em 1em}}</style>
<h1>{label}</h1><p>{message}</p><form method=post><input type=hidden name=token value="{TOKEN}"><button>Launch {label}</button></form>"""
        self.send_response(200)
        self.send_header("Content-Type","text/html; charset=utf-8")
        self.send_header("Cache-Control","no-store")
        self.send_header("Content-Security-Policy","frame-ancestors 'none'; form-action 'self'")
        self.end_headers()
        self.wfile.write(html.encode())

    def do_GET(self):
        if self.valid():
            self.page("Open the application on this WSL desktop.")

    def do_POST(self):
        if not self.valid():
            return
        expected = ("token="+TOKEN).encode()
        if self.headers.get("Content-Length")!=str(len(expected)) or self.rfile.read(len(expected))!=expected:
            self.send_error(403)
            return
        proc = processes.get(self.path)
        if proc and proc.poll() is None:
            self.page("The application is already running. Select its window.")
            return
        try:
            processes[self.path]=subprocess.Popen([str(APPS[self.path][1])],cwd=HOME,start_new_session=True)
        except OSError as exc:
            self.send_error(500,str(exc))
            return
        self.page("Launch requested. Look for the application window on your desktop.")

if __name__=="__main__":
    print("Presentation launcher at http://"+HOST,flush=True)
    HTTPServer(("127.0.0.1",48732),Launcher).serve_forever()
