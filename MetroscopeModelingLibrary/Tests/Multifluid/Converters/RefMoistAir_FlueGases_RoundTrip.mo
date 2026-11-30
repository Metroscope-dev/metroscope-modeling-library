within MetroscopeModelingLibrary.Tests.Multifluid.Converters;
model RefMoistAir_FlueGases_RoundTrip "Round-trip regression test for compressor bleed air"
  extends MetroscopeModelingLibrary.Utilities.Icons.Tests.MultifluidTestIcon;

  import MetroscopeModelingLibrary.Utilities.Units;
  package Medium = MetroscopeModelingLibrary.Utilities.Media.RefMoistAirMedium;

  MetroscopeModelingLibrary.RefMoistAir.BoundaryConditions.Source feed(
    P_0=inletPressure,
    Q_0=massFlowRate,
    T_0=inletTemperature,
    h_0=inletEnthalpy)
    annotation (Placement(transformation(extent={{-90,-10},{-70,10}})));
  MetroscopeModelingLibrary.MultiFluid.Converters.RefMoistAir_to_FlueGases toFlueGases
    annotation (Placement(transformation(extent={{-40,-10},{-20,10}})));
  MetroscopeModelingLibrary.MultiFluid.Converters.FlueGases_to_RefMoistAir toRefMoistAir
    annotation (Placement(transformation(extent={{20,-10},{40,10}})));
  MetroscopeModelingLibrary.RefMoistAir.BoundaryConditions.Sink receiver
    annotation (Placement(transformation(extent={{70,-10},{90,10}})));

  // Illustrative compressor bleed air operating point.
  parameter Units.Pressure inletPressure=16e5;
  parameter Units.Temperature inletTemperature=673.15;
  parameter Units.PositiveMassFlowRate massFlowRate=5;
  parameter Units.MassFraction waterMassFraction=0.01;
  final parameter Units.SpecificEnthalpy inletEnthalpy=Medium.specificEnthalpy(
    Medium.setState_pTX(inletPressure, inletTemperature, {waterMassFraction, 1 - waterMassFraction}));

equation
  feed.P_out = inletPressure;
  feed.h_out = inletEnthalpy;
  feed.Xi_out[1] = waterMassFraction;
  receiver.Q_in = massFlowRate;

  assert(abs(receiver.P_in - inletPressure) < 1e-3, "Round trip changed the absolute pressure.");
  assert(abs(feed.Q_out + massFlowRate) < 1e-6, "Round trip changed the mass flow rate or its direction.");
  assert(abs(receiver.T_in - inletTemperature) < 1e-3, "Round trip changed the temperature.");
  assert(abs(toRefMoistAir.sink.Xi_in[3] - waterMassFraction) < 1e-8, "The FlueGases stream has an incorrect water mass fraction.");
  assert(abs(receiver.Xi_in[1] - waterMassFraction) < 1e-8, "Round trip changed the water mass fraction.");
  assert(abs(receiver.h_in - inletEnthalpy) < 1, "Round trip changed the moist air specific enthalpy.");

  connect(feed.C_out, toFlueGases.inlet)
    annotation (Line(points={{-75,0},{-40,0}}, color={0,127,127}));
  connect(toFlueGases.outlet, toRefMoistAir.inlet)
    annotation (Line(points={{-20,0},{20,0}}, color={95,95,95}));
  connect(toRefMoistAir.outlet, receiver.C_in)
    annotation (Line(points={{40,0},{75,0}}, color={0,127,127}));

  annotation (experiment(StopTime=1, Tolerance=1e-6));
end RefMoistAir_FlueGases_RoundTrip;
