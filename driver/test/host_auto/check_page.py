"""Generate the actual AP root HTML and check form/anchor structure."""
import argparse
from html.parser import HTMLParser
from pathlib import Path
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument("--compiler", required=True)
args = parser.parse_args()
root = Path(__file__).resolve().parents[2]
out = root / ".pio/host-auto"
out.mkdir(parents=True, exist_ok=True)
preview = r'''
#include <fstream>
#include "test/host_auto/fixture.h"
#include "src/control/lead_stop_learning.cpp"
#include "src/web/ap_web.cpp"
int main(int argc,char **argv){
  if(argc!=2)return 1;
  WebServer server;
  mirrorWebSendRoot(server,300);
  std::ofstream(argv[1])<<server.body;
  return server.status==200?0:1;
}
'''
cpp = out / "preview.cpp"
cpp.write_text(preview, encoding="utf-8")
exe = out / "preview.exe"
compiler = Path(args.compiler)
cmd = [str(compiler)] + (["c++"] if compiler.stem == "zig" else [])
subprocess.run(cmd + ["-std=c++17", "-Wall", "-Wextra", "-Werror",
    "-I" + str(root / "test/host_tuning/stubs"),
    "-I" + str(root / "test/host_auto/stubs"),
    "-I" + str(root / "test/host_profiles/stubs"), "-I" + str(root),
    str(cpp), "-o", str(exe)], check=True)
html = out / "preview.html"
subprocess.run([str(exe), str(html)], check=True)

class Page(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = set()
        self.links = []
        self.forms = []
        self.form = None
        self.numbers = 0
        self.auto_checkbox = False
        self.number_fields = {}
        self.details = []
        self.folded_sections = set()
    def handle_starttag(self, tag, attributes):
        a = dict(attributes)
        if "id" in a:
            assert a["id"] not in self.ids, "duplicate id: " + a["id"]
            self.ids.add(a["id"])
        if tag == "details":
            self.details.append(a.get("id"))
            if a.get("id") in {"positions", "tuning", "learning", "device"}:
                assert "open" not in a, "secondary section expands by default"
                self.folded_sections.add(a["id"])
        if tag == "a" and a.get("href", "").startswith("#"):
            self.links.append(a["href"][1:])
        if tag == "form":
            assert self.form is None, "nested form"
            self.form = a.get("action")
            self.forms.append(self.form)
        if tag == "input":
            if a.get("type") == "number":
                self.numbers += 1
                self.number_fields.setdefault(self.form, set()).add(a.get("name"))
            if self.form == "/auto-tune" and a.get("type") == "checkbox":
                self.auto_checkbox = a.get("name") == "enabled" and a.get("value") == "1"
    def handle_endtag(self, tag):
        if tag == "details":
            assert self.details, "unmatched disclosure end"
            self.details.pop()
        if tag == "form":
            assert self.form is not None, "unmatched form end"
            self.form = None

page = Page()
page.feed(html.read_text(encoding="utf-8"))
assert page.form is None and page.numbers == 18 and page.auto_checkbox
assert all(anchor in page.ids for anchor in page.links)
assert page.forms.count("/auto-tune") == 1 and "/restart" in page.forms
assert page.forms.count("/positions/reset") == 1
assert "initial_skip" in page.number_fields["/tuning"]
assert page.forms.count("/learning/criteria") == 1
assert page.number_fields["/learning/criteria"] == {"overshoot", "undershoot", "streak", "step"}
assert len(page.number_fields["/tuning"]) == 14
assert html.read_text(encoding="utf-8").index("id='learning'") < html.read_text(encoding="utf-8").index("action='/learning/criteria'")
assert "name='viewport'" in html.read_text(encoding="utf-8")
assert not page.details and page.folded_sections == {"positions", "tuning", "learning", "device"}
content = html.read_text(encoding="utf-8")
assert content.index("id='auto'") < content.index("id='restartButton'") < content.index("id='tuning'") < content.index("id='learning'") < content.index("id='device'")
print(f"PASS actual AP HTML: {len(page.forms)} separate forms, 18 tuning inputs, auto checkbox, valid anchors, mobile viewport; {html}")
