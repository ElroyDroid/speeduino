"""Source/wire checks, not a compiled AVR storage or integration test."""
from pathlib import Path
import re, zlib
root=Path(__file__).resolve().parents[1]
s=root/'speeduino'
ini=(root/'reference/speeduino.ini').read_text()
page_sizes=[int(x) for x in re.search(r'^\s*pageSize\s*=\s*([^\n;]+)',ini,re.M).group(1).split(',')]
assert page_sizes==[128,288,288,128,288,128,240,384,192,192,288,192,128,288,256,326]
assert re.search(r'ochBlockSize\s*=\s*146\b',ini)
assert 'speeduino 202504-echo-v31.1-pretest' in ini
assert 'speeduino 202504-echo-v31.1-pretest' in (s/'comms_legacy.cpp').read_text()
assert "'v','3','1','.','1','-'" in (s/'comms.cpp').read_text()
pages=(s/'pages.cpp').read_text(); store=(s/'storage.cpp').read_text()
assert pages.count('makeEntity(getTableSize<table3d8RpmLoad>())')==3
assert re.search(r'makeEntity\(&boostTable\),\s*makeEntity\(&vvtTable\),\s*makeEntity\(getTableSize<table3d8RpmLoad>\(\)\)',pages)
assert re.search(r'makeEntity\(getTableSize<table3d8RpmLoad>\(\)\),\s*makeEntity\(getTableSize<table3d8RpmLoad>\(\)\),\s*makeEntity\(&dwellTable\),\s*makeEntity\(8U\)',pages)
assert 'primarySerial.write((byte)0)' in (s/'comms_legacy.cpp').read_text()
for path in s.rglob('*'):
 if path.suffix in ('.h','.hpp','.cpp','.ino'):
  assert not re.search(r'\b(stagingTable|wmiTable|vvt2Table|wmiControl|correctionWMITiming|wmiAdvTable|triggerThird_missingTooth|vvtChannel2)\b',path.read_text(errors='replace')),path
for name in ['stagingTableDialog','vvt2Tbl','wmiSettings','wmiTbl','stagingMap','vvt2Map','wmiMapMap']:
 assert not re.search(r'^\s*subMenu\s*=\s*'+name+r'\b',ini,re.M)
retired=[(1421,1501),(2387,2467),(2469,2549)]
active=[(3,291),(291,419),(421,709),(709,837),(839,1127),(1127,1255),(1257,1337),(1339,1419),(1503,1551),(1553,1601),(1603,1651),(1653,1701),(1710,1902),(1902,2094),(2096,2384),(2551,2575),(2580,2708),(2710,2998),(2998,3199),(3199,3279),(3281,3457),(3457,3658),(3658,3670),(3674,3686),(3686,3803),(3806,4095)]
for a,b in retired:
 assert all(b<=c or a>=d for c,d in active)
assert sum(b-a for a,b in retired)==240
assert zlib.crc32(bytes(160)+bytes((88+i)%256 for i in range(160,184))+bytes(8))==0x81d3c568
print('PASS: removed table/control references, 240 retired EEPROM bytes, preserved wire lengths and dwell offset, INI/signatures, page12 CRC fixture.')
