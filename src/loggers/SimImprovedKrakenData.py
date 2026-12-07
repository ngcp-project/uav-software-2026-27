#!/usr/bin/env python3
import json
import math
import os
import random
import sys
import time
from pathlib import Path
from typing import Any

sys.path.append(str(Path(__file__).resolve().parents[1]))

# Use this script to generate simulated Kraken data from SITL telemetry.
# Configure the simulated emitter location on line 32 and 33

from loggers.kraken_logger import (  # noqa: E402
    SPECTRUM_BIN_COUNT,
    calculate_spectrum_metrics,
    update_temporal_metrics,
)
from state.mission_state_utils import load_state, update_state  # noqa: E402


BASE_DIR = Path(__file__).resolve().parents[2]
LOG_DIR = BASE_DIR / "logs" / "kraken"
LOG_DIR.mkdir(parents=True, exist_ok=True)

RUN_ID = time.strftime("%Y-%m-%d_%HH%MM%SS")
OUT_FILE = LOG_DIR / f"sim_doa_{RUN_ID}.jsonl"

# Simulated RF emitter location.
EMITTER_LAT = -35.35180
EMITTER_LON = 149.16020

BASE_FREQUENCY_HZ = 416_588_000
POOR_READ_PROB = 0.08
MEDIUM_READ_PROB = 0.20
POLL_INTERVAL = 0.05
SAVE_SPECTRUM = os.environ.get("KRAKEN_SAVE_SPECTRUM", "0").lower() in {
    "1",
    "true",
    "yes",
    "on",
}


def wrap_angle_360(angle_deg: float) -> float:
    return angle_deg % 360.0


def finite_float(value: object) -> float | None:
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    return parsed if math.isfinite(parsed) else None


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    lat1_rad = math.radians(lat1)
    lat2_rad = math.radians(lat2)
    dlon_rad = math.radians(lon2 - lon1)

    x = math.sin(dlon_rad) * math.cos(lat2_rad)
    y = (
        math.cos(lat1_rad) * math.sin(lat2_rad)
        - math.sin(lat1_rad) * math.cos(lat2_rad) * math.cos(dlon_rad)
    )
    return wrap_angle_360(math.degrees(math.atan2(x, y)))


def make_spectrum(doa_deg: float, quality: str) -> tuple[float, list[float]]:
    if quality == "good":
        peak_strength = random.uniform(8.0, 16.0)
        peak_width_deg = random.uniform(2.5, 5.0)
        noise_level = 0.08
        secondary_peaks: list[tuple[float, float, float]] = []
    elif quality == "medium":
        peak_strength = random.uniform(3.0, 8.0)
        peak_width_deg = random.uniform(5.0, 12.0)
        noise_level = 0.18
        secondary_peaks = []
    else:
        peak_strength = random.uniform(2.0, 6.0)
        peak_width_deg = random.uniform(10.0, 20.0)
        noise_level = 0.35
        secondary_peaks = [
            (
                random.uniform(0.0, 360.0),
                random.uniform(1.0, peak_strength),
                random.uniform(4.0, 20.0),
            )
        ]

    peak_unit_angle = wrap_angle_360(90.0 - doa_deg)
    powers: list[float] = []
    for bin_index in range(SPECTRUM_BIN_COUNT):
        distance = abs(bin_index - peak_unit_angle) % 360.0
        distance = min(distance, 360.0 - distance)
        primary_peak = peak_strength * math.exp(
            -0.5 * (distance / peak_width_deg) ** 2
        )

        secondary_power = 0.0
        for angle, strength, width in secondary_peaks:
            secondary_distance = abs(bin_index - angle) % 360.0
            secondary_distance = min(secondary_distance, 360.0 - secondary_distance)
            secondary_power += strength * math.exp(
                -0.5 * (secondary_distance / width) ** 2
            )

        powers.append(
            max(
                1.0
                + primary_peak
                + secondary_power
                + random.uniform(0.0, noise_level),
                1e-9,
            )
        )

    maximum_power = max(powers)
    papr_db = 10.0 * math.log10(maximum_power / (sum(powers) / len(powers)))
    spectrum_db = [
        10.0 * math.log10(max(power, 1e-12) / maximum_power)
        for power in powers
    ]
    minimum_db = min(spectrum_db)
    spectrum = [round(value - minimum_db, 2) for value in spectrum_db]
    return round(papr_db, 6), spectrum


def build_record(telem: dict[str, Any], seq: int) -> dict[str, Any] | None:
    telemetry_time_ms = finite_float(telem.get("t_rx_ms"))
    aircraft_lat = finite_float(telem.get("lat_deg"))
    aircraft_lon = finite_float(telem.get("lon_deg"))

    if (
        telemetry_time_ms is None
        or aircraft_lat is None
        or aircraft_lon is None
        or not -90.0 <= aircraft_lat <= 90.0
        or not -180.0 <= aircraft_lon <= 180.0
    ):
        return None

    t_rx_ms = int(telemetry_time_ms)
    yaw_deg = finite_float(telem.get("yaw_deg"))

    true_doa = bearing_deg(
        aircraft_lat,
        aircraft_lon,
        EMITTER_LAT,
        EMITTER_LON,
    )

    read_roll = random.random()
    if read_roll < POOR_READ_PROB:
        quality = "poor"
        noise_std_deg = 35.0
    elif read_roll < POOR_READ_PROB + MEDIUM_READ_PROB:
        quality = "medium"
        noise_std_deg = 15.0
    else:
        quality = "good"
        noise_std_deg = 4.0

    doa_deg = wrap_angle_360(true_doa + random.gauss(0.0, noise_std_deg))
    doa_papr_db, spectrum = make_spectrum(doa_deg, quality)

    gps_heading_deg = wrap_angle_360(yaw_deg) if yaw_deg is not None else None
    compass_heading_deg = (
        wrap_angle_360(gps_heading_deg + random.uniform(-1.0, 1.0))
        if gps_heading_deg is not None
        else None
    )
    record: dict[str, Any] = {
        "t_rx_ms": t_rx_ms,
        "source_timestamp_ms": t_rx_ms,
        "run_id": RUN_ID,
        "seq": seq,
        "vfo_index": 0,
        "raw_field_count": 17 + SPECTRUM_BIN_COUNT,
        "doa_angle_convention": "compass",
        "spectrum_angle_convention": "unit_circle",
        "doa_deg": round(doa_deg, 4),
        "doa_papr_db": doa_papr_db,
        "rssi_power_db": round(-random.uniform(12.0, 55.0), 2),
        "frequency_hz": BASE_FREQUENCY_HZ,
        "antenna_array_arrangement": "UCA",
        "latency_ms": round(random.uniform(60.0, 180.0), 2),
        "station_id": "SIM_KRAKEN",
        "lat_deg": round(aircraft_lat, 7),
        "lon_deg": round(aircraft_lon, 7),
        "gps_heading_deg": round(gps_heading_deg, 4) if gps_heading_deg is not None else None,
        "compass_heading_deg": (
            round(compass_heading_deg, 4) if compass_heading_deg is not None else None
        ),
        "heading_sensor": "GPS",
        **calculate_spectrum_metrics(spectrum),
    }

    if SAVE_SPECTRUM:
        record["doa_spectrum"] = spectrum

    return update_temporal_metrics(record)


def get_telemetry_log_path() -> Path | None:
    path_str = load_state().get("telemetry_log")
    return Path(path_str) if path_str else None


def parse_json_line(line: str) -> dict[str, Any] | None:
    try:
        record = json.loads(line)
    except json.JSONDecodeError:
        return None
    return record if isinstance(record, dict) else None


def main() -> None:
    print(f"Writing simulated Kraken log to: {OUT_FILE}")
    print("Waiting for telemetry log path in mission_state.json ...")

    telemetry_file: Path | None = None
    seq = 0

    with open(OUT_FILE, "a", encoding="utf-8") as out_file:
        update_state("kraken_log", str(OUT_FILE))

        while telemetry_file is None or not telemetry_file.exists():
            telemetry_file = get_telemetry_log_path()
            if telemetry_file is None or not telemetry_file.exists():
                time.sleep(POLL_INTERVAL)
                continue

        print(f"Following telemetry file: {telemetry_file}")

        with open(telemetry_file, "r", encoding="utf-8") as telemetry_fp:
            telemetry_fp.seek(0, 2)

            while True:
                line = telemetry_fp.readline()
                if not line:
                    time.sleep(POLL_INTERVAL)
                    continue

                telem = parse_json_line(line)
                if telem is None:
                    continue

                record = build_record(telem, seq)
                if record is None:
                    print(
                        "Skipping telemetry sample with invalid timestamp or GPS coordinates: "
                        f"seq={telem.get('seq')}"
                    )
                    continue

                out_file.write(json.dumps(record, allow_nan=False) + "\n")
                out_file.flush()
                seq += 1


if __name__ == "__main__":
    main()
