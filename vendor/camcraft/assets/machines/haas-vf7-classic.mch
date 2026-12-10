{
  "general": {
    "model": "HAAS VF-7 CLASSIC",
    "vendor": "Camcraft",
    "kind": "mill",
    "description": "A Haas VF-7 with the classic (pre-NGC) control, 3-axis (#5083). TYPICAL VALUES FOR A 40-TAPER VF-7 OF ABOUT 2005, NOT A MAKER'S SHEET: the owner confirms each one at the machine. Travel X 2134, Y 813, Z 762 mm (84 x 32 x 30 in); 7500 rpm spindle, 14.9 kW (20 hp); cutting feed 12.7 m/min (500 in/min), rapid 15.2 m/min (600 in/min); 20-pocket tool changer, CAT40. The Haas post uses its Classic control generation by default. The classic output always writes the O word, writes no G187, and refuses the coolant codes M7 and M73. No 4th axis is stated."
  },
  "kinematics": { "default": {
    "units": { "length": "mm", "angle": "degrees" },
    "parts": [
      { "id": "base", "name": "table", "type": "table", "parts": [
        { "id": "col", "name": "Z", "type": "linear", "travel": { "min": -762.0, "max": 762.0 }, "safe_retract": 0.0, "parts": [
          { "id": "sld", "name": "X", "type": "linear", "travel": { "min": -2134.0, "max": 2134.0 }, "parts": [
            { "id": "ram", "name": "Y", "type": "linear", "travel": { "min": -813.0, "max": 813.0 } }
          ] }
        ] },
        { "id": "head", "name": "head", "type": "head",
          "spindle": { "max_speed": 7500.0, "power": 14.9, "rigid_tapping": true },
          "tool_station": { "coolants": [ { "name": "Flood", "mCode": "M8" } ] } }
      ] }
    ] } },
  "controller": { "post": "Haas", "haas_control": "classic", "synced_configuration": { "parts": {
    "X": { "coordinate": 0, "max_normal_speed": 12700.0, "max_rapid_speed": 15240.0 },
    "Y": { "coordinate": 1, "max_normal_speed": 12700.0, "max_rapid_speed": 15240.0 },
    "Z": { "coordinate": 2, "max_normal_speed": 12700.0, "max_rapid_speed": 15240.0 }
  } } },
  "tooling": { "number_of_tools": 20, "spindle_mount": "CAT40", "default_holder": "CAT40 ER32" }
}
