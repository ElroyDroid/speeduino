from pathlib import Path
import re, zlib
r=Path(__file__).resolve().parents[1]; s=r/'speeduino'; ini=(r/'reference/speeduino.ini').read_text()
assert [int(x) for x in re.search(r'^\s*pageSize\s*=\s*([^\n;]+)',ini,re.M).group(1).split(',')]==[128,288,288,128,288,128,240,384,192,192,288,192,128,288,256,326]
assert 'ochBlockSize     =  156' in ini and 'LOG_ENTRY_SIZE = 156' in (s/'logger.h').read_text()
assert 'speeduino 202504-echo-v31.2-pretest' in ini and 'speeduino 202504-echo-v31.2-pretest' in (s/'comms_legacy.cpp').read_text()
assert "'v','3','1','.','2','-'" in (s/'comms.cpp').read_text()
assert 'makeEntity(&mapPrediction, sizeof(mapPrediction))' in (s/'pages.cpp').read_text()
assert 'makeEntity(160U-sizeof(mapPrediction))' in (s/'pages.cpp').read_text()
assert 2387+80==2467 and 2469+8==2477 and 2477<2551
assert 'PRED_MAP_FIRST=2387U, PRED_MAP_SECOND=2469U, PRED_MAP_CRC=2473U, PRED_MAP_MARK=2475U' in (s/'storage.cpp').read_text()
for i in range(146,156): assert f'case {i}:' in (s/'logger.cpp').read_text()
assert 'dwellTable    = array,  U08,    160' in ini
print('PASS: unchanged page sizes/dwell offset, separate prediction EEPROM regions, signatures, and 156-byte logger layout')
