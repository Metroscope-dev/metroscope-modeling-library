within MetroscopeModelingLibrary.MultiFluid.HeatExchangers;
model RadiantEvaporator "0D RadiantEvaporator"
  extends MetroscopeModelingLibrary.Utilities.Icons.KeepingScaleIcon;
  import MetroscopeModelingLibrary.Utilities.Units;
  package WaterSteamMedium = MetroscopeModelingLibrary.Utilities.Media.WaterSteamMedium;

  parameter Boolean faulty = false "Enable thermal fouling";
  Units.Percentage fouling "Reduction in heat transfer coefficient in percent";

  Units.Power W_heating "Heat absorbed during preheating";
  Units.Power W_vap "Heat absorbed during evaporation";
  Units.SpecificEnthalpy h_vap_sat;
  Units.SpecificEnthalpy h_liq_sat;
  Units.Temperature Tsat;
  Units.MassFlowRate Q_cold;
  Units.MassFlowRate Q_hot;
  Units.Temperature T_cold_in;
  Units.Temperature T_hot_in;
  Units.Temperature T_cold_out;
  Units.Temperature T_hot_out;
  Units.Temperature Trad "Mean absolute flue-gas temperature";
  Units.MassFraction x_steam_out "Vapor mass fraction at the water-steam outlet";
  Units.DifferentialTemperature T_approach
    "Water inlet temperature difference to saturation";
  Units.DifferentialTemperature T_superheated
    "Water outlet temperature difference to saturation";
  Units.DifferentialTemperature DT_hot_in_side;
  Units.DifferentialTemperature DT_hot_out_side;
  Units.DifferentialTemperature DT_stage_junction
    "Hot-to-cold temperature difference between the two heat exchange stages";
  Units.DifferentialTemperature pinch;

  FlueGases.BaseClasses.IsoPFlowModel hot_side_vaporising
    annotation (Placement(transformation(extent={{10,-10},{-10,10}}, rotation=180, origin={-14,0})));
  FlueGases.BaseClasses.IsoPFlowModel hot_side_heating
    annotation (Placement(transformation(extent={{10,-10},{-10,10}}, rotation=180, origin={16,0})));
  WaterSteam.Pipes.FrictionPipe cold_side_pipe
    annotation (Placement(transformation(extent={{-10,10},{10,-10}}, rotation=270, origin={0,60})));
  WaterSteam.BaseClasses.IsoPFlowModel cold_side_heating
    annotation (Placement(transformation(extent={{10,10},{-10,-10}}, origin={0,30},
        rotation=90)));
  WaterSteam.BaseClasses.IsoPFlowModel cold_side_vaporising
    annotation (Placement(transformation(extent={{10,10},{-10,-10}}, origin={0,-40},
        rotation=90)));

  WaterSteam.Connectors.Inlet C_cold_in annotation (Placement(transformation(extent={{-9,90},{11,110}}), iconTransformation(extent={{-10,90},{10,110}})));
  WaterSteam.Connectors.Outlet C_cold_out annotation (Placement(transformation(extent={{-10,-110},{10,-90}}),iconTransformation(extent={{-10,-110},{10,-90}})));
  FlueGases.Connectors.Inlet C_hot_in annotation (Placement(transformation(extent={{-50,-10},{-30,10}}), iconTransformation(extent={{-50,-10},{-30,10}})));
  FlueGases.Connectors.Outlet C_hot_out annotation (Placement(transformation(extent={{30,-10},{50,10}}), iconTransformation(extent={{30,-10},{50,10}})));
  Utilities.Interfaces.GenericReal Kfr_cold "Cold-side friction coefficient"
    annotation (Placement(transformation(extent={{-40,56},{-48,64}}), iconTransformation(extent={{-40,56},{-48,64}})));
  Utilities.Interfaces.GenericReal Krad(unit="W/K4", start=1e-4) "Effective radiative heat transfer coefficient including area"
    annotation (Placement(transformation(extent={{-40,-64},{-48,-56}}), iconTransformation(extent={{-40,-64},{-48,-56}})));
protected
  WaterSteamMedium.SaturationProperties sat "Saturation properties after the inlet pressure drop";
equation
  // Failure modes
  if not faulty then
    fouling = 0;
  end if;

  // Definitions
  Q_cold = cold_side_heating.Q;
  Q_hot = hot_side_vaporising.Q;
  T_cold_in = cold_side_pipe.T_in;
  T_cold_out = cold_side_vaporising.T_out;
  T_hot_in = hot_side_vaporising.T_in;
  T_hot_out = hot_side_heating.T_out;
  sat = WaterSteamMedium.setSat_p(cold_side_pipe.P_out);
  Tsat = WaterSteamMedium.saturationTemperature_sat(sat);
  h_vap_sat = WaterSteamMedium.dewEnthalpy(sat);
  h_liq_sat = WaterSteamMedium.bubbleEnthalpy(sat);

  // Preheat the water to saturated liquid.
  T_approach = Tsat - T_cold_in;
  T_superheated = T_cold_out - Tsat;
  hot_side_heating.W = -W_heating;
  cold_side_heating.W = W_heating;
  cold_side_heating.h_out = max(cold_side_heating.h_in, h_liq_sat);

  // The evaporation duty determines the enthalpy of the full outlet flow.
  hot_side_vaporising.W = -W_vap;
  cold_side_vaporising.W = W_vap;
  x_steam_out = WaterSteamMedium.vapourQuality(cold_side_vaporising.state_out);
  W_vap = Krad*(1 - fouling/100)*(Trad^4 - Tsat^4);
  Trad = (T_hot_in + T_hot_out)/2;

  DT_hot_in_side = T_hot_in - T_cold_out;
  DT_hot_out_side = T_hot_out - T_cold_in;
  DT_stage_junction = hot_side_vaporising.T_out - cold_side_heating.T_out;
  pinch = min(DT_stage_junction, min(DT_hot_in_side, DT_hot_out_side));
  assert(cold_side_vaporising.h_out >= h_liq_sat and cold_side_vaporising.h_out <= h_vap_sat,
    "The radiant evaporator water outlet enthalpy is outside the boiling range.", AssertionLevel.warning);
  assert(pinch > 0, "A negative pinch is reached", AssertionLevel.warning);
  assert(pinch > 1 or pinch < 0, "A very low pinch (<1) is reached", AssertionLevel.warning);

  connect(hot_side_vaporising.C_out, hot_side_heating.C_in)
    annotation (Line(points={{-4,0},{6,0}},   color={95,95,95}));
  connect(cold_side_pipe.C_out, cold_side_heating.C_in)
    annotation (Line(points={{0,50},{0,40}},           color={28,108,200}));
  connect(cold_side_heating.C_out, cold_side_vaporising.C_in)
    annotation (Line(points={{0,20},{0,-30}},   color={28,108,200}));

  connect(cold_side_pipe.C_in, C_cold_in) annotation (Line(points={{0,70},{0,86},{0,100},{1,100}}, color={28,108,200}));
  connect(cold_side_vaporising.C_out, C_cold_out) annotation (Line(points={{0,-50},{0,-100}},                   color={28,108,200}));
  connect(hot_side_vaporising.C_in, C_hot_in) annotation (Line(points={{-24,0},{-40,0}}, color={95,95,95}));
  connect(cold_side_pipe.Kfr, Kfr_cold) annotation (Line(points={{-4,60},{-44,60}}, color={0,0,127}));
  connect(hot_side_heating.C_out, C_hot_out) annotation (Line(points={{26,0},{40,0}}, color={95,95,95}));
  annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-40,-100},{40,100}},
        grid={1,2}), graphics={
        Rectangle(
          extent={{-30,100},{30,-100}},
          lineColor={153,153,153},
          lineThickness=0,
          fillColor={135,135,135},
          fillPattern=FillPattern.Solid),
        Line(
          points={{0,100},{-30,60},{30,20},{-29,-20},{30,-60},{0,-100}},
          color={28,108,200},
          thickness=1),
        Rectangle(
          extent={{-40,100},{-30,-100}},
          lineColor={0,0,0},
          lineThickness=0,
          fillColor={255,95,15},
          fillPattern=FillPattern.Forward),
        Rectangle(
          extent={{30,100},{40,-100}},
          lineColor={0,0,0},
          lineThickness=0,
          fillColor={255,95,15},
          fillPattern=FillPattern.Forward)}),
    Diagram(coordinateSystem(preserveAspectRatio=false, extent={{-40,-100},{40,100}},
        grid={1,2})),
    Documentation(info="<html>
<p>Stationary 0D evaporator for subcritical boiling with isobaric preheating and evaporation. The radiative evaporation duty uses the mean absolute hot-side temperature and an effective coefficient Krad that includes the heat transfer area. Fouling reduces Krad by the specified percentage. A lumped isenthalpic FrictionPipe at the water inlet applies the cold-side pressure drop using Kfr_cold and the inlet water density. Preheating and evaporation take place at the resulting outlet pressure. The single water-steam outlet carries the full mass flow. Its enthalpy comes from the heat balance and x_steam_out reports the corresponding vapor mass fraction.</p>
<p>Use this model for an outlet in the boiling range. The model checks the outlet enthalpy against the saturated liquid and vapor enthalpies and evaluates the pinch at both ends and at the junction between the two stages. A downstream superheater or separator can be added as a separate system component where required.</p>
</html>"));
end RadiantEvaporator;
