within MetroscopeModelingLibrary.SensorsControl.SteelworksGases;
model TemperatureSensor
  package SteelworksGasesMedium = MetroscopeModelingLibrary.Utilities.Media.SteelworksGasesMedium;
  extends Partial.SensorsControl.TemperatureSensor(
    redeclare MetroscopeModelingLibrary.SteelworksGases.Connectors.Inlet C_in,
    redeclare MetroscopeModelingLibrary.SteelworksGases.Connectors.Outlet C_out,
    redeclare MetroscopeModelingLibrary.SteelworksGases.BaseClasses.IsoPHFlowModel flow_model,
    redeclare package Medium = SteelworksGasesMedium) annotation (IconMap(primitivesVisible=true));

  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.SteelworksGasesSensorIcon;
  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.TemperatureIcon;

end TemperatureSensor;
