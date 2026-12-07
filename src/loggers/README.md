# Logger scripts

Run the scripts from the project root. Each command runs in its own terminal.

## Real Kraken hardware

Run:

```bash
python3 src/loggers/telemetry_logger.py
python3 src/loggers/kraken_logger.py
python3 src/loggers/fusion_logger.py
```

`telemetry_logger.py` records ArduPilot telemetry from SITL or the aircraft.
Telemetry logging starts when logging is enabled. `kraken_logger.py` reads the
real Kraken DOA endpoint. `fusion_logger.py` combines the Kraken and telemetry
logs.

## Simulated Kraken data

For a simulated emitter whose bearing changes with the SITL aircraft position,
run:

```bash
python3 src/loggers/telemetry_logger.py
python3 src/loggers/SimImprovedKrakenData.py
python3 src/loggers/fusion_logger.py
```

The improved simulator reads the active telemetry log, calculates a bearing to
the configured emitter, and adds simulated noise. It skips samples without
valid GPS coordinates.


## Testing the Kraken logger without hardware

`SimKrakenEndpoint.py` serves simulated Kraken HTTP data for
`kraken_logger.py` to read. In separate terminals, run:

```bash
python3 src/loggers/SimKrakenEndpoint.py
python3 src/loggers/kraken_logger.py
```

This is optional; it is mainly useful for testing the logger’s endpoint parsing.
The simulator and a real Kraken endpoint both use port 8081 by default, so
don’t run both on that port at the same time.

Logs are written under `logs/kraken`, `logs/telemetry`, and `logs/fusion`.
