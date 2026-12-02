{
  pkgs ? import <nixpkgs> { },
}:

pkgs.python3Packages.buildPythonApplication {
  pname = "canzepy";
  version = "0.1.0";
  pyproject = true;

  src = pkgs.lib.cleanSource ./.;

  build-system = [ pkgs.python3Packages.setuptools ];
  dependencies = [ pkgs.python3Packages.pyserial ];

  # Runs "python -m unittest discover" against a simulated dongle.
  nativeCheckInputs = [ pkgs.python3Packages.unittestCheckHook ];
  pythonImportsCheck = [ "canzepy" ];

  meta = {
    description = "Enumerate the values of a Renault Kangoo ZE through an ELM327 dongle";
    license = pkgs.lib.licenses.gpl3Plus;
    mainProgram = "canzepy";
  };
}
