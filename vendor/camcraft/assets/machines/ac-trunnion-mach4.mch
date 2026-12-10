{
  "general": { "model": "AC TRUNNION 5-AXIS (MACH4, EXAMPLE)", "vendor": "Camcraft", "kind": "mill",
    "description": "EXAMPLE (#1970): an XYZAC table-table trunnion for the Mach4 post. A tilts the table about X and carries the C platter. Every number in this file is invented, round and for a small desktop mill; it is not the data of any real machine. Replace the travels, the A pivot, the C offset and the feeds with your machine's measured values before you cut. The control does not do tool-tip control (controller.rtcp false), so a tilted program depends on the A pivot and C offset." },
  "kinematics": { "default": {
    "units": { "length": "mm", "angle": "degrees" },
    "parts": [
      { "id": "base", "name": "table", "type": "table", "parts": [
        { "id": "a_axis", "name": "A", "type": "rotary", "axis": [1.0, 0.0, 0.0],
          "travel": { "min": -120.0, "max": 30.0 }, "resolution": 0.001,
          "pivot": [0.0, 0.0, -80.0], "rollover": false, "parts": [
          { "id": "c_axis", "name": "C", "type": "rotary", "axis": [0.0, 0.0, 1.0],
            "travel": { "min": -720.0, "max": 720.0 }, "resolution": 0.001,
            "offset": [0.0, 0.0, 20.0], "rollover": true }
        ] },
        { "id": "x_axis", "name": "X", "type": "linear", "travel": { "min": -150.0, "max": 150.0 }, "parts": [
          { "id": "y_axis", "name": "Y", "type": "linear", "travel": { "min": -100.0, "max": 100.0 } }
        ] },
        { "id": "z_axis", "name": "Z", "type": "linear", "travel": { "min": -120.0, "max": 0.0 }, "safe_retract": 0.0, "parts": [
          { "id": "head", "name": "head", "type": "head",
            "spindle": { "min_speed": 1000.0, "max_speed": 24000.0 },
            "tool_station": { "max_tool_length": 80.0, "max_tool_diameter": 12.0,
              "coolants": [ { "name": "Flood", "mCode": "M8" }, { "name": "Mist", "mCode": "M7" } ] } }
        ] }
      ] }
    ] } },
  "controller": {
    "post": "Mach4",
    "rtcp": false,
    "synced_configuration": { "parts": {
      "X": { "coordinate": 0, "max_normal_speed": 3000.0, "max_rapid_speed": 5000.0 },
      "Y": { "coordinate": 1, "max_normal_speed": 3000.0, "max_rapid_speed": 5000.0 },
      "Z": { "coordinate": 2, "max_normal_speed": 2000.0, "max_rapid_speed": 3000.0 },
      "A": { "coordinate": 3, "max_normal_speed": 3600.0, "max_rapid_speed": 7200.0 },
      "C": { "coordinate": 4, "max_normal_speed": 3600.0, "max_rapid_speed": 7200.0 }
    } }
  },
  "tooling": { "number_of_tools": 1 }
}
