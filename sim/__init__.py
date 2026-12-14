"""Offline physics + code-in-the-loop simulator for mavic_finder (Phase 1).

Components:
  - dsp_bridge: ctypes wrapper calling exact compiled C DSP from src/pluto_snr/pluto_snr.c
  - antennas:   real measured 2D Maple 14 dBi pattern + backlobes + 3D array + table cal sim
  - signals:    dynamic PAL FM video, real IQ replay (FPV / Mavic O3 / room clutter), interferers
  - frontend:   Rician Doppler multipath, prop/banking fades, HMC7992 leakage, AD9363 LPF & ADC
  - sweeps:     hardware geometry, switch isolation, Offset-LO edge-case, and real-IQ sweeps
"""
from .dsp_bridge import PlutoDspC, CMD_FPV, CMD_FPV_OFF, CMD_MAVIC, CMD_SPEC
from .antennas import (
    MaplePatch2D,
    AntennaPort,
    AntennaArray,
    inverted_t_array,
    field_helmet_20261206_array,
    legacy_3ant_array,
)
from .signals import PalFmSignal, RealIqReplay, AdjacentFpvInterferer, WifiBurstInterferer, FS_HZ
from .frontend import CHANNEL_PRESETS, FlightChannel, GeometricChannel, RfFrontend, quantize_pluto_i16
from .world import (
    PLUTOSKY_R2_5658_LINK,
    SimClock,
    DroneTarget,
    HelmetPose,
    SimBmi160,
    PilotController,
    fspl_db,
)
from .virtual_rx import (
    PLUTOSKY_R2_GAIN_NF_TABLE,
    PLUTOSKY_R2_NF_AT56_DB,
    PLUTOSKY_R2_NOISE_DBFS_AT56,
    VirtualPlutoSnrRx,
)

__all__ = [
    "PlutoDspC", "CMD_FPV", "CMD_FPV_OFF", "CMD_MAVIC", "CMD_SPEC",
    "MaplePatch2D", "AntennaPort", "AntennaArray", "inverted_t_array",
    "field_helmet_20261206_array", "legacy_3ant_array",
    "PalFmSignal", "RealIqReplay", "AdjacentFpvInterferer", "WifiBurstInterferer", "FS_HZ",
    "CHANNEL_PRESETS", "FlightChannel", "GeometricChannel", "RfFrontend", "quantize_pluto_i16",
    "PLUTOSKY_R2_5658_LINK", "SimClock", "DroneTarget", "HelmetPose", "SimBmi160", "PilotController", "fspl_db",
    "PLUTOSKY_R2_GAIN_NF_TABLE", "PLUTOSKY_R2_NF_AT56_DB", "PLUTOSKY_R2_NOISE_DBFS_AT56",
    "VirtualPlutoSnrRx",
]
