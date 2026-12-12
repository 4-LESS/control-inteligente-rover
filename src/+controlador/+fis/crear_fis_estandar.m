function fis_bundle = crear_fis_estandar(fc)
%CREAR_FIS_ESTANDAR Construye los tres sistemas Sugeno (sugfis) estandar.
%   fis_bundle = controlador.fis.crear_fis_estandar(fc)
%
%   Define explicitamente con el Fuzzy Logic Toolbox (sugfis) la arquitectura
%   Triple FIS Sugeno de seguimiento de trayectorias para el rover 6WD Rocker-Bogie:
%     - fis_steering       (FIS-1): 3 entradas -> 3 salidas, 8 reglas TSK
%     - fis_regularization (FIS-2): 3 entradas -> 1 salida,  8 reglas TSK
%     - fis_speed          (FIS-3): 3 entradas -> 1 salida,  8 reglas TSK
%
%   Todas las variables de entrada utilizan pares de funciones de membresia
%   complementarias (zmf + smf = 1, particion de Ruspini) y T-norma producto
%   (AndMethod = 'prod', DefuzzificationMethod = 'wtaver').

%% =========================================================================
%% FIS-1: Steering Gain Scheduling & Slip Compensation (3 inputs -> 3 outputs)
%% =========================================================================
fis1 = sugfis('Name', 'FIS1_Steering_Gains', ...
    'AndMethod', 'prod', ...
    'OrMethod', 'probor', ...
    'DefuzzificationMethod', 'wtaver');

% Escalas equivalentes al punto de cruce 0.5 de las gaussianas originales:
% exp(-(x/s)^2) = 0.5  <=>  x = s * sqrt(ln(2)) ~= 0.8326 * s
% En zmf/smf sobre [0, b], el cruce 0.5 ocurre en b/2 => b = 2 * 0.8326 * s
b_head = 1.665 * fc.heading_error_scale;
b_lat  = 1.665 * fc.lateral_error_scale;
b_slip = fc.slip_loss_scale;

% Input 1: Heading Error Magnitude |e_theta| [rad]
fis1 = addInput(fis1, [0 0.6], 'Name', 'HeadingError');
fis1 = addMF(fis1, 'HeadingError', 'zmf', [0 b_head], 'Name', 'Small');
fis1 = addMF(fis1, 'HeadingError', 'smf', [0 b_head], 'Name', 'Large');

% Input 2: Lateral Error Magnitude |e_lat| = |atan(e_d / L_la)| [rad]
fis1 = addInput(fis1, [0 0.6], 'Name', 'LateralError');
fis1 = addMF(fis1, 'LateralError', 'zmf', [0 b_lat], 'Name', 'Small');
fis1 = addMF(fis1, 'LateralError', 'smf', [0 b_lat], 'Name', 'Large');

% Input 3: Yaw Slip Loss Index (1 - rho_est) [-]
fis1 = addInput(fis1, [0 0.6], 'Name', 'SlipIndex');
fis1 = addMF(fis1, 'SlipIndex', 'zmf', [0 b_slip], 'Name', 'Low');
fis1 = addMF(fis1, 'SlipIndex', 'smf', [0 b_slip], 'Name', 'High');

% Output 1: Heading Gain g_heading
fis1 = addOutput(fis1, [0 12], 'Name', 'HeadingGain');
fis1 = addMF(fis1, 'HeadingGain', 'constant', fc.g_heading_small, 'Name', 'LowGain');
fis1 = addMF(fis1, 'HeadingGain', 'constant', fc.g_heading_large, 'Name', 'HighGain');

% Output 2: Lateral Gain g_lateral (incorporates slip boost explicitly)
g_lat_s_nom  = fc.g_lateral_small;
g_lat_l_nom  = fc.g_lateral_large;
g_lat_s_slip = fc.g_lateral_small * (1 + fc.slip_lat_boost);
g_lat_l_slip = fc.g_lateral_large * (1 + fc.slip_lat_boost);

fis1 = addOutput(fis1, [0 15], 'Name', 'LateralGain');
fis1 = addMF(fis1, 'LateralGain', 'constant', g_lat_s_nom,  'Name', 'Low_Nominal');
fis1 = addMF(fis1, 'LateralGain', 'constant', g_lat_l_nom,  'Name', 'High_Nominal');
fis1 = addMF(fis1, 'LateralGain', 'constant', g_lat_s_slip, 'Name', 'Low_SlipBoost');
fis1 = addMF(fis1, 'LateralGain', 'constant', g_lat_l_slip, 'Name', 'High_SlipBoost');

% Output 3: Curvature Feedforward Multiplier k_ff_mult
% Cuando SlipIndex = High (rho_est <= 1 - slip_loss_scale), amplifica kappa_p
rho_high_slip = max(1 - fc.slip_loss_scale, 0.5);
k_ff_high = 1 + fc.slip_ff_gain * (1 / rho_high_slip - 1);

fis1 = addOutput(fis1, [1 2], 'Name', 'CurvatureFFGain');
fis1 = addMF(fis1, 'CurvatureFFGain', 'constant', 1.0,       'Name', 'Nominal');
fis1 = addMF(fis1, 'CurvatureFFGain', 'constant', k_ff_high, 'Name', 'SlipCompensated');

% Complete 2x2x2 Rule Base (8 explicit rules):
% [HeadingError, LateralError, SlipIndex, HeadingGain, LateralGain, CurvatureFFGain, Weight, AND(1)]
rules1 = [
    1 1 1  1 1 1  1 1;  % R1: Small H, Small L, Low  Slip -> LowG,  Low_Nom,  Nom
    1 1 2  1 3 2  1 1;  % R2: Small H, Small L, High Slip -> LowG,  Low_Slip, SlipComp
    1 2 1  1 2 1  1 1;  % R3: Small H, Large L, Low  Slip -> LowG,  High_Nom, Nom
    1 2 2  1 4 2  1 1;  % R4: Small H, Large L, High Slip -> LowG,  High_Slip,SlipComp
    2 1 1  2 1 1  1 1;  % R5: Large H, Small L, Low  Slip -> HighG, Low_Nom,  Nom
    2 1 2  2 3 2  1 1;  % R6: Large H, Small L, High Slip -> HighG, Low_Slip, SlipComp
    2 2 1  2 2 1  1 1;  % R7: Large H, Large L, Low  Slip -> HighG, High_Nom, Nom
    2 2 2  2 4 2  1 1;  % R8: Large H, Large L, High Slip -> HighG, High_Slip,SlipComp
];
fis1 = addRule(fis1, rules1);

%% =========================================================================
%% FIS-2: ICR Dynamic Regularization / Actuator Damping (3 inputs -> 1 output)
%% =========================================================================
fis2 = sugfis('Name', 'FIS2_ICR_Regularization', ...
    'AndMethod', 'prod', ...
    'OrMethod', 'probor', ...
    'DefuzzificationMethod', 'wtaver');

% Input 1: ICR Angle Step |delta_eta| [rad]
fis2 = addInput(fis2, [0 0.30], 'Name', 'ICRChange');
fis2 = addMF(fis2, 'ICRChange', 'zmf', [0 fc.icr_change_scale], 'Name', 'Low');
fis2 = addMF(fis2, 'ICRChange', 'smf', [0 fc.icr_change_scale], 'Name', 'High');

% Input 2: Predicted Servo Lag [rad]
fis2 = addInput(fis2, [0 0.15], 'Name', 'ServoLag');
fis2 = addMF(fis2, 'ServoLag', 'zmf', [0 fc.servo_error_scale], 'Name', 'Low');
fis2 = addMF(fis2, 'ServoLag', 'smf', [0 fc.servo_error_scale], 'Name', 'High');

% Input 3: Tracking Error Urgency in [0, 1]
fis2 = addInput(fis2, [0 1], 'Name', 'ErrorUrgency');
fis2 = addMF(fis2, 'ErrorUrgency', 'zmf', [0 1], 'Name', 'Low');
fis2 = addMF(fis2, 'ErrorUrgency', 'smf', [0 1], 'Name', 'High');

% Output: Damping factor lambda_total
% Cuando Urgency = Low, factor contexto = 1.0; cuando High, factor = 0.15
lam_icr = fc.lambda_icr;
lam_srv = fc.lambda_servo + fc.lambda_steer_rate;
lam_both = lam_icr + lam_srv;

fis2 = addOutput(fis2, [0 0.15], 'Name', 'DampingFactor');
fis2 = addMF(fis2, 'DampingFactor', 'constant', 0.0,             'Name', 'None');
fis2 = addMF(fis2, 'DampingFactor', 'constant', 0.15 * lam_icr,  'Name', 'VeryLow_ICR');
fis2 = addMF(fis2, 'DampingFactor', 'constant', 0.15 * lam_srv,  'Name', 'VeryLow_Servo');
fis2 = addMF(fis2, 'DampingFactor', 'constant', 0.15 * lam_both, 'Name', 'Low_Urgent');
fis2 = addMF(fis2, 'DampingFactor', 'constant', lam_icr,         'Name', 'Moderate_ICR');
fis2 = addMF(fis2, 'DampingFactor', 'constant', lam_srv,         'Name', 'Moderate_Servo');
fis2 = addMF(fis2, 'DampingFactor', 'constant', lam_both,        'Name', 'High_Damping');

% Complete 2x2x2 Rule Base (8 explicit rules):
% [ICRChange, ServoLag, ErrorUrgency, DampingFactor, Weight, AND(1)]
rules2 = [
    1 1 1  1  1 1;  % R1: Low ICR,  Low Servo,  Low Urgency  -> None
    1 1 2  1  1 1;  % R2: Low ICR,  Low Servo,  High Urgency -> None
    1 2 1  6  1 1;  % R3: Low ICR,  High Servo, Low Urgency  -> Moderate_Servo
    1 2 2  3  1 1;  % R4: Low ICR,  High Servo, High Urgency -> VeryLow_Servo
    2 1 1  5  1 1;  % R5: High ICR, Low Servo,  Low Urgency  -> Moderate_ICR
    2 1 2  2  1 1;  % R6: High ICR, Low Servo,  High Urgency -> VeryLow_ICR
    2 2 1  7  1 1;  % R7: High ICR, High Servo, Low Urgency  -> High_Damping
    2 2 2  4  1 1;  % R8: High ICR, High Servo, High Urgency -> Low_Urgent
];
fis2 = addRule(fis2, rules2);

%% =========================================================================
%% FIS-3: Longitudinal Speed Supervisor (3 inputs -> 1 output, 8 rules)
%% =========================================================================
fis3 = sugfis('Name', 'FIS3_Speed_Supervisor', ...
    'AndMethod', 'prod', ...
    'OrMethod', 'probor', ...
    'DefuzzificationMethod', 'wtaver');

% Input 1: Curvature Demand |eta_peak| [rad]
fis3 = addInput(fis3, [0 1.0], 'Name', 'CurvatureDemand');
fis3 = addMF(fis3, 'CurvatureDemand', 'zmf', [0 fc.curve_eta_scale], 'Name', 'Straight');
fis3 = addMF(fis3, 'CurvatureDemand', 'smf', [0 fc.curve_eta_scale], 'Name', 'Curved');

% Input 2: Combined Actuator & Tracking Stress in [0, 1]
fis3 = addInput(fis3, [0 1], 'Name', 'ActuatorStress');
fis3 = addMF(fis3, 'ActuatorStress', 'zmf', [0 1], 'Name', 'Low');
fis3 = addMF(fis3, 'ActuatorStress', 'smf', [0 1], 'Name', 'High');

% Input 3: Yaw Slip Loss Index (1 - rho_est) [-]
fis3 = addInput(fis3, [0 0.6], 'Name', 'SlipIndex');
fis3 = addMF(fis3, 'SlipIndex', 'zmf', [0 b_slip], 'Name', 'Low');
fis3 = addMF(fis3, 'SlipIndex', 'smf', [0 b_slip], 'Name', 'High');

% Output: Target Virtual Speed s_fuzzy [m/s]
fis3 = addOutput(fis3, [0.2 0.7], 'Name', 'SpeedTarget');
fis3 = addMF(fis3, 'SpeedTarget', 'constant', fc.s_fast,  'Name', 'Fast');
fis3 = addMF(fis3, 'SpeedTarget', 'constant', fc.s_mid,   'Name', 'Moderate');
fis3 = addMF(fis3, 'SpeedTarget', 'constant', fc.s_curve, 'Name', 'CurveNominal');
fis3 = addMF(fis3, 'SpeedTarget', 'constant', fc.s_slow,  'Name', 'SlowSafe');

% Complete 2x2x2 Rule Base (8 explicit rules, algebraically equivalent to w1..w4):
% [CurvatureDemand, ActuatorStress, SlipIndex, SpeedTarget, Weight, AND(1)]
rules3 = [
    1 1 1  1  1 1;  % R1: Straight, Low Stress,  Low Slip  -> Fast
    1 1 2  1  1 1;  % R2: Straight, Low Stress,  High Slip -> Fast
    1 2 1  2  1 1;  % R3: Straight, High Stress, Low Slip  -> Moderate
    1 2 2  2  1 1;  % R4: Straight, High Stress, High Slip -> Moderate
    2 1 1  3  1 1;  % R5: Curved,   Low Stress,  Low Slip  -> CurveNominal
    2 1 2  4  1 1;  % R6: Curved,   Low Stress,  High Slip -> SlowSafe
    2 2 1  4  1 1;  % R7: Curved,   High Stress, Low Slip  -> SlowSafe
    2 2 2  4  1 1;  % R8: Curved,   High Stress, High Slip -> SlowSafe
];
fis3 = addRule(fis3, rules3);

fis_bundle.fis_steering = fis1;
fis_bundle.fis_regularization = fis2;
fis_bundle.fis_speed = fis3;
end
