; HSMW-CL v2 scale=0.001mm moves=10
; Outside climb contour around two rounded ends, with the pick at X20
; halfway along the top wall. Cutter-centre coordinates for a 6 mm tool.
START 0 0 5000
Rapid 20000 38000 5000
Plunge 20000 38000 -2000 F100000
Feed 20000 30000 -2000 F500000
Feed 40000 30000 -2000 F500000
Arc 40000 10000 -2000 F500000 I40000 J20000 S-1
Feed 0 10000 -2000 F500000
Arc 0 30000 -2000 F500000 I0 J20000 S-1
Feed 20000 30000 -2000 F500000
Feed 20000 38000 -2000 F500000
Rapid 20000 38000 5000
