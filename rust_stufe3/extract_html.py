# Zieht die drei HTML-Seiten UNVERAENDERT aus web_server.cpp (zwischen R"rawliteral( und )rawliteral")
import re, sys
src = open(sys.argv[1], encoding="utf-8").read()
names = {"PAGE_HTML": "page.html", "AUDIO_HTML": "audio.html", "DEBUG_HTML": "debug.html"}
for var, fn in names.items():
    m = re.search(r'static const char ' + var + r'\[\] PROGMEM = R"rawliteral\((.*?)\)rawliteral";', src, re.S)
    assert m, var
    open(sys.argv[2] + "/" + fn, "w", encoding="utf-8", newline="").write(m.group(1))
    print(fn, len(m.group(1).encode("utf-8")))
