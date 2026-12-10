{
  "general": { "model": "Grbl laser cutter", "vendor": "Camcraft", "kind": "laser" },
  "kinematics": { "default": {
    "units": { "length": "mm", "angle": "degrees" },
    "parts": [
      { "id": "base", "name": "table", "type": "table", "parts": [
        { "id": "gantry", "name": "Y", "type": "linear", "parts": [
          { "id": "carriage", "name": "X", "type": "linear" }
        ] },
        { "id": "beam", "name": "laser head", "type": "head" }
      ] }
    ] } },
  "controller": { "post": "Grbl 1.1 Laser", "synced_configuration": { "parts": {
    "X": { "coordinate": 0 },
    "Y": { "coordinate": 1 }
  } } },
  "tooling": { "number_of_tools": 1 }
}
