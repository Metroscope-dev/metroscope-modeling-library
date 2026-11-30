within MetroscopeModelingLibrary.Partial.Sensors;
partial model FlowSensor
  extends BaseSensor(faulty_flow_rate=faulty)                                   annotation(IconMap(primitivesVisible=true));
  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.InlineSensorIcon;
  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.FlowIcon;

  import MetroscopeModelingLibrary.Utilities.Units;
  import MetroscopeModelingLibrary.Utilities.Constants;

  parameter Units.VolumeFlowRate Qv_0 = Q_0/1000;

  Units.VolumeFlowRate Qv(start=Qv_0, nominal=Qv_0);
  Real Q_lm(start=Qv_0*Constants.m3s_to_lm, nominal=Qv_0*Constants.m3s_to_lm); // Flow rate in liter per minute;
  Real Q_th(start=Q_0*Constants.kgs_to_th, nominal=Q_0*Constants.kgs_to_th); // Flow rate in tons per hour
  Real Q_lbs(start=Q_0*Constants.kgs_to_lbs, nominal=Q_0*Constants.kgs_to_lbs); // Flow rate in pounds per second;
  Real Q_Mlbh(start=Q_0*Constants.kgs_to_Mlbh, nominal=Q_0*Constants.kgs_to_Mlbh); // Flow rate in pounds per second;
  Real Q_lbh(start=Q_0*Constants.kgs_to_lbh, nominal= Q_0*Constants.kgs_to_lbh); // Flow rate in pounds per hour
  Real Q_klbh(start=Q_0*Constants.kgs_to_klbh, nominal=Q_0*Constants.kgs_to_klbh); // Flow rate in kilo pounds per hour
  Real Q_ft3h(start=Qv_0*Constants.m3s_to_ft3h, nominal= Q_0*Constants.m3s_to_ft3h); // Volumetric flow rate in cubic foot per hour
  Real Q_Nm3h; // Normo m3 per hour

  // Sensor signal parameters
  parameter Boolean display_output = true "Used to switch ON or OFF output display";
  parameter Real Q_start = 100 "Write here the build value of the quantity. This value will be used in the simulation." annotation(Dialog(tab="General", group="Sensor signal parameters"));
  parameter String display_unit = "kg/s" "Specify the display unit"    annotation(choices(choice="kg/s", choice="m3/s", choice="l/m", choice="t/h", choice="lb/s", choice="Mlb/h", choice="klb/h", choice="lb/h", choice="ft3/h", choice="Nm3/hr"),
    Dialog(tab="General", group="Sensor signal parameters"));

  // Normom3/hr standard
  parameter Real Normo_pressure =  1;
  parameter Real Normo_Temperature = 15;


  // Failure modes
  parameter Boolean faulty = false annotation(Dialog(tab="Faulty mode", group="Flow bias"));

  replaceable BaseClasses.IsoPHFlowModel normo_flow_model
    annotation (Placement(transformation(extent={{38,-74},{58,-54}})));
  replaceable BoundaryConditions.FluidSource Normo_Source
    annotation (Placement(transformation(extent={{-98,-74},{-78,-54}})));
  replaceable BoundaryConditions.FluidSink fluidSink
    annotation (Placement(transformation(extent={{76,-74},{96,-54}})));
  replaceable PressureSensor         Normo_pressurSensor
    annotation (Placement(transformation(extent={{-60,-74},{-40,-54}})));
  replaceable TemperatureSensor         Normo_temperatureSensor
    annotation (Placement(transformation(extent={{-24,-74},{-4,-54}})));
equation

  Normo_pressurSensor.P_barA = Normo_pressure;
  Normo_temperatureSensor.T_degC = Normo_Temperature;
  normo_flow_model.Q = flow_model.Q;
  normo_flow_model.Xi =  flow_model.Xi;

  Qv = Q / Medium.density(state);
  Q_lm = Qv * Constants.m3s_to_lm;
  Q_th = Q * Constants.kgs_to_th;
  Q_lbs = Q * Constants.kgs_to_lbs;
  Q_Mlbh = Q * Constants.kgs_to_Mlbh;
  Q_lbh = Q * Constants.kgs_to_lbh;
  Q_klbh = Q * Constants.kgs_to_klbh;
  Q_ft3h = Qv * Constants.m3s_to_ft3h;
  Q_Nm3h = normo_flow_model.Qv*3600;



  connect(normo_flow_model.C_out, fluidSink.C_in)
    annotation (Line(points={{58,-64},{81,-64}}, color={0,0,0}));
  connect(Normo_pressurSensor.C_in, Normo_Source.C_out)
    annotation (Line(points={{-60,-64},{-83,-64}}, color={95,95,95}));
  connect(normo_flow_model.C_in, Normo_temperatureSensor.C_out)
    annotation (Line(points={{38,-64},{-4,-64}}, color={95,95,95}));
  connect(Normo_temperatureSensor.C_in,Normo_pressurSensor. C_out)
    annotation (Line(points={{-24,-64},{-40,-64}}, color={95,95,95}));
  annotation (Icon(graphics={Text(
        extent={{-100,-160},{102,-200}},
        textColor={0,0,0},
        textString=if display_output then
                   if display_unit == "m3/s" then DynamicSelect("",String(Qv)+" m3/s")
                   else if display_unit == "l/m" then DynamicSelect("",String(Q_lm)+" l/m")
                   else if display_unit == "t/h" then DynamicSelect("",String(Q_th)+" t/h")
                   else if display_unit == "lb/s" then DynamicSelect("",String(Q_lbs)+" lb/s")
                   else if display_unit == "Mlb/h" then DynamicSelect("",String(Q_Mlbh)+" Mlb/h")
                   else if display_unit == "Nm3/hr" then DynamicSelect("",String(Q_Nm3h)+" Nm3/hr")
                   else DynamicSelect("",String(Q)+" kg/s")
                   else "")}));
end FlowSensor;
