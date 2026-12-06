"""Explicitly provisional 6S battery voltage and charge simulation."""
import math


class BatteryModel:
    def __init__(self, capacity_ah, series_cells, pack_resistance_ohm,
                 ocv_per_cell, initial_soc=1.0, reserve_soc=0.2):
        self.capacity_ah = float(capacity_ah)
        self.cells = int(series_cells)
        self.resistance = float(pack_resistance_ohm)
        self.curve = [(float(soc), float(voltage)) for soc, voltage in ocv_per_cell]
        self.soc = float(initial_soc)
        self.reserve_soc = float(reserve_soc)
        self.amp_hours_used = 0.0
        self.voltage_v = self.open_circuit_voltage()
        self.current_a = 0.0
        if (self.capacity_ah <= 0 or self.cells <= 0 or self.resistance < 0 or
                not 0 < self.soc <= 1 or not 0 < self.reserve_soc < 1 or
                len(self.curve) < 2 or self.curve[0][0] != 0 or self.curve[-1][0] != 1 or
                any(b[0] <= a[0] or b[1] < a[1] for a,b in zip(self.curve,self.curve[1:]))):
            raise ValueError('invalid provisional battery configuration')

    def open_circuit_voltage(self):
        soc = self.soc
        for (s0,v0),(s1,v1) in zip(self.curve,self.curve[1:]):
            if soc <= s1:
                return self.cells*(v0+(v1-v0)*(soc-s0)/(s1-s0))
        return self.cells*self.curve[-1][1]

    def step(self, current_a, dt_s):
        current = float(current_a)
        dt = float(dt_s)
        if not math.isfinite(current) or not math.isfinite(dt) or current < 0 or dt < 0:
            raise ValueError('battery current and dt must be finite and nonnegative')
        used = current*dt/3600
        self.amp_hours_used += used
        self.soc = max(0.0, self.soc-used/self.capacity_ah)
        self.current_a = current
        self.voltage_v = max(0.0, self.open_circuit_voltage()-current*self.resistance)
        return self.voltage_v

    @property
    def reserve_reached(self):
        return self.soc <= self.reserve_soc
