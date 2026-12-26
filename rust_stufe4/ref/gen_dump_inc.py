# schneidet aus den Originalen heraus, was dump_ref.cpp unveraendert uebersetzt
import sys, re
helpers, persistent, out = sys.argv[1:4]
h = open(helpers, encoding='utf-8', errors='replace').read().replace('\r\n', '\n')
p = open(persistent, encoding='utf-8', errors='replace').read().replace('\r\n', '\n')
init = re.search(r'^ROM uint8_t SHA_INITIALIZATION\[\].*$', h, re.M).group(0)
a = h.index('//!< f_write() of buffer .. end')
b = h.index('//!< true if the header block holds')
t = p.index('ROM persistent_data_t PERSISTENT_DATA[]=')
e = p.index('\n', p.index('ROM unsigned PERSISTENT_DATA_ENTRIES', t))
open(out + '/dump_original.inc', 'w').write(p[t:e] + '\n' + init + '\n' + h[a:b])
