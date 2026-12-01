import sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from models.imu_model import ImuModel

for hz in (100, 200, 500):
    m = ImuModel()
    count = hz * 10
    payload = b''.join(f'IMU,{i},{i*1000000//hz},1,2,3,4,5,6,25,1,1\n'.encode() for i in range(count))
    start = time.perf_counter()
    m.ingest(payload)
    parsing = time.perf_counter()-start
    start = time.perf_counter()
    for _ in range(30):
        m.updatePlot(1000, 10, 'angle', [True, True, True], '自动', True)
    plotting = (time.perf_counter()-start)/30
    print(f'{hz} Hz synthetic: parsed={m.history.received}/{count}, parse_ms={parsing*1000:.1f}, plot_model_avg_ms={plotting*1000:.2f}')
