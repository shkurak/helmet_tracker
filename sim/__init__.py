"""Offline physics + code-in-the-loop simulator for mavic_finder (Phase 1).

Components:
  - dsp_bridge: ctypes wrapper calling exact compiled C DSP from src/pluto_snr/pluto_snr.c
  - antennas:   real measured 2D Maple 14 dBi pattern + backlobes + 3D array + table cal sim
  - signals:    dynamic PAL FM video, real IQ replay (FPV / Mavic O3 / room clutter), interferers
  - frontend:   Rician Doppler multipath, prop/banking fades, HMC7992 leakage, AD9363 LPF & ADC
  - sweeps:     hardware geometry, switch isolation, Offset-LO edge-case, and real-IQ sweeps
"""
from .dsp_bridge import PlutoDspC, CMD_FPV, CMD_FPV_OFF, CMD_MAVIC, CMD_SPEC
from .antennas import MaplePatch2D, AntennaPort, AntennaArray, inverted_t_array, legacy_3ant_array
from .signals import PalFmSignal, RealIqReplay, AdjacentFpvInterferer, WifiBurstInterferer, FS_HZ
from .frontend import FlightChannel, RfFrontend, quantize_pluto_i16
from .world import SimClock, DroneTarget, HelmetPose, SimBmi160, PilotController, fspl_db
from .virtual_rx import VirtualPlutoSnrRx

__all__ = [
    "PlutoDspC", "CMD_FPV", "CMD_FPV_OFF", "CMD_MAVIC", "CMD_SPEC",
    "MaplePatch2D", "AntennaPort", "AntennaArray", "inverted_t_array", "legacy_3ant_array",
    "PalFmSignal", "RealIqReplay", "AdjacentFpvInterferer", "WifiBurstInterferer", "FS_HZ",
    "FlightChannel", "RfFrontend", "quantize_pluto_i16",
    "SimClock", "DroneTarget", "HelmetPose", "SimBmi160", "PilotController", "fspl_db",
    "VirtualPlutoSnrRx",
]
