# SPDX-License-Identifier: GPL-3.0-only
# pcb_rel.nl -- The netlist of pcb_rel.pcb, made up for the tests
# Copyright (c) 2026 Jakob Kastelic

part R1 resistor value 1K swap 1,2 name rel.g.a
part R2 resistor value 1K swap 1,2 name rel.g.b
part R3 resistor value 1K swap 1,2 name rel.g.c
part R4 resistor value 1K swap 1,2 name rel.g.z
part C1 capacitor value 10N swap 1,2 name rel.g.m
part C2 capacitor value 10N swap 1,2 name rel.g.n
part R5 resistor value 1K swap 1,2 name rel.g.d
net A R1.1 R2.1 R3.1 R5.1
net B R1.2 R4.1 C1.1 C2.1
net GND global C1.2 C2.2 R2.2 R3.2 R4.2 R5.2
