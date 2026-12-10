{
  "general": { "model": "SainSmart Genmitsu 3030-PROVer Ultra", "vendor": "Camcraft", "kind": "router" },
  "kinematics": { "default": {
    "units": { "length": "mm", "angle": "degrees" },
    "parts": [
      { "id": "base", "name": "table", "type": "table", "parts": [
        { "id": "col", "name": "Z", "type": "linear", "travel": { "min": -78.0, "max": 78.0 }, "parts": [
          { "id": "ram", "name": "Y", "type": "linear", "travel": { "min": -300.0, "max": 300.0 }, "parts": [
            { "id": "sld", "name": "X", "type": "linear", "travel": { "min": -300.0, "max": 300.0 } }
          ] }
        ] },
        { "id": "head", "name": "head", "type": "head",
          "spindle": { "min_speed": 6000.0, "max_speed": 30000.0, "power": 0.71 } }
      ] }
    ] } },
  "controller": { "post": "Grbl 1.1", "synced_configuration": { "parts": {
    "X": { "coordinate": 0, "max_normal_speed": 2000.0, "max_rapid_speed": 2000.0 },
    "Y": { "coordinate": 1, "max_normal_speed": 2000.0, "max_rapid_speed": 2000.0 },
    "Z": { "coordinate": 2, "max_normal_speed": 2000.0, "max_rapid_speed": 2000.0 }
  } } }
}
