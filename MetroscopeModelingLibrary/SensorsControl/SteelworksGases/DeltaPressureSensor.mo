within MetroscopeModelingLibrary.SensorsControl.SteelworksGases;
model DeltaPressureSensor
  package SteelworksGasesMedium = MetroscopeModelingLibrary.Utilities.Media.SteelworksGasesMedium;

  extends Partial.SensorsControl.DeltaPressureSensor(
    redeclare MetroscopeModelingLibrary.SteelworksGases.Connectors.Inlet C_in,
    redeclare MetroscopeModelingLibrary.SteelworksGases.Connectors.Outlet C_out,
    redeclare package Medium = SteelworksGasesMedium) annotation (IconMap(primitivesVisible=true));

  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.OutlineSensorIcon;
  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.DeltaPressureIcon;

end DeltaPressureSensor;
