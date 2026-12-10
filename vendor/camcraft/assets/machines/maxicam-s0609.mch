{
  "general": {
    "model": "MAXICAM S0609",
    "vendor": "Camcraft",
    "kind": "mill",
    "description": "MAXI-S 0609 router with the owner's Weihong NK105 G2 control (CamCraft #5200). The NK105 G2 post is tracked in #5203. MachineTools.com lists 600 x 900 x 100 mm for the MAXI-S 0609. The MachineTo supplier tables for the MAXI-S 0609 A and B give the same work area, a 1.5 kW spindle, and 6000 mm/min rapid travel. The A table lists 0 to 24000 rpm and 4000 mm/min feed. The B table lists 0 to 18000 rpm and 5000 mm/min feed. The spindle and feed limits remain unspecified."
  },
  "kinematics": { "default": {
    "units": { "length": "mm", "angle": "degrees" },
    "parts": [
      { "id": "base", "name": "table", "type": "table", "parts": [
        { "id": "col", "name": "Z", "type": "linear", "travel": { "min": -100.0, "max": 100.0 }, "parts": [
          { "id": "ram", "name": "Y", "type": "linear", "travel": { "min": -900.0, "max": 900.0 }, "parts": [
            { "id": "sld", "name": "X", "type": "linear", "travel": { "min": -600.0, "max": 600.0 } }
          ] }
        ] },
        { "id": "head", "name": "head", "type": "head",
          "spindle": { "power": 1.5, "rigid_tapping": false } }
      ] }
    ] } },
  "controller": { "synced_configuration": { "parts": {
    "X": { "coordinate": 0, "max_rapid_speed": 6000.0 },
    "Y": { "coordinate": 1, "max_rapid_speed": 6000.0 },
    "Z": { "coordinate": 2 }
  } } },
  "tooling": { "number_of_tools": 1, "tool_change": "manual" }
}
