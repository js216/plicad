# SPDX-License-Identifier: GPL-3.0-only
# pcb_roots.nl -- The netlist of pcb_roots.pcb, made up for the tests
# Copyright (c) 2026 Jakob Kastelic

part R1 resistor value 1K swap 1,2 name roots.q.r1
part R2 resistor value 1K swap 1,2 name roots.q.r2
part C1 capacitor value 1N swap 1,2 name roots.s.c1
part C2 capacitor value 1N swap 1,2 name roots.s.c2
net D1 R1.2 C1.1
net D2 R2.2 C2.1
net GND global R1.1 R2.1 C1.2 C2.2
