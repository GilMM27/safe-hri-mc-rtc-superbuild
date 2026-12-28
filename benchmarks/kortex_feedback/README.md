# Kortex feedback-only probe

Measures asynchronous BaseCyclic UDP feedback requests at a nominal 1 kHz. The probe opens a UDP session and calls `RefreshFeedback_callback`. It does not send actuator commands or alter servoing mode. Run with the normal hardware controller stopped. The CSV contains request intervals and callback latency in microseconds, plus the SDK error code. A latency of -1 indicates a callback that did not arrive before the observation ended.

Build against the SDK used by mc_kortex:

```sh
sdk=../build/mc_kortex/kortex_api/2.6.0
c++ -std=c++17 -O2 -D_OS_UNIX -pthread \
  -I"$sdk/include" -I"$sdk/include/client" -I"$sdk/include/common" \
  -I"$sdk/include/messages" -I"$sdk/include/client_stubs" \
  benchmarks/kortex_feedback/probe.cpp "$sdk/lib/release/libKortexApiCpp.a" \
  -o /tmp/kinova-feedback-probe
```

For a 30-second probe using the local Kortex configuration, pass the credentials via standard input:

```sh
python - <<'PY'
import pathlib, subprocess, yaml
config = yaml.safe_load((pathlib.Path.home()/'.config/mc_rtc/mc_rtc.yaml').read_text())['Kortex']['kinova']
with open('/tmp/kinova-feedback-probe.csv', 'w') as output:
    subprocess.run(['taskset', '-c', '4-7', '/tmp/kinova-feedback-probe', config['ip'], '30000'],
                   input=config['username']+'\n'+config['password']+'\n', text=True, stdout=output, check=True)
PY
```

Adjust the CPU mask for the hardware controller allocation on the test machine.
