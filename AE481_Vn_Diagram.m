%% Pipelined V-n diagram
if ~exist('selectedDesign', 'var') || ~selectedDesign.valid
    % Fallback if run independently
    if ~exist('in', 'var'), aircraft_inputs; end
    if ~exist('values_kg', 'var'), values_kg = Weight_Predict(in); end
    m_kg = values_kg(1);
    %m_kg = 5789.66;
    S = 88.64; % Default fallback area
else
    m_kg = selectedDesign.mass.mTO_kg;
    %m_kg = 5789.66;
    S = selectedDesign.S_m2;
end

fprintf('mass kg: %.2f\n', m_kg);

% --- 1. Aircraft & Atmospheric Parameters ---
W_lbs  = m_kg * in.kgToLb;          % Aircraft weight [lbs]
W_N    = m_kg * in.g0;              % Aircraft weight [N]

S_ft2  = S * 10.7639104167;         % Wing reference area [ft^2]
AR     = in.AR;                     % Wing aspect ratio
b      = sqrt(AR * S);              % Wing span [m]
c_bar  = S / b;                     % Mean geometric chord [m]
WS_SI  = W_N / S;                   % Wing loading [N/m^2]
WS_imp = W_lbs / S_ft2;             % Wing loading [lbs/ft^2]

% Altitude density using standard atmosphere matching pipeline
h_ft   = in.altitude_ft;            % [ft]
h_m    = h_ft * 0.3048;             % [m]
rho_SL = 1.225;                     % Sea-level air density [kg/m^3]
T0 = 288.15; p0 = 101325; L = 0.0065; R = 287.05287; g_acc = 9.80665;
Tisa = T0 - L * h_m;
p_alt = p0 * (Tisa/T0)^(g_acc/(R*L));
rho = p_alt / (R * Tisa);           % Flight altitude air density [kg/m^3]
sigma  = rho / rho_SL;              % Density ratio (Eq. 11.1)
a_snd  = sqrt(1.4 * R * Tisa);      % Speed of sound at flight altitude [m/s]
g      = g_acc;                     % Gravity [m/s^2]

% --- 2. Aerodynamic & Design Speed Inputs ---
Cl_max    = in.CLmax_clean;         % Clean max lift coefficient
Cl_min    = -1.4;                   % Negative max lift coefficient
Lambda_c2 = 0;                      % Mid-chord sweep angle [deg]
kappa     = 0.97;                   % Empirical section lift-curve factor (Eq. 11.6)

% Unit conversion factors & Eq. (11.1) airspeed conversions
ms_to_kts  = 1.94384;
kts_to_ms  = 1 / ms_to_kts;
eas_to_tas = @(V_eas) V_eas ./ sqrt(sigma); % Eq. (11.1): V_TAS = V_EAS / sqrt(sigma)
tas_to_eas = @(V_tas) V_tas .* sqrt(sigma); % Eq. (11.1): V_EAS = V_TAS * sqrt(sigma)

% Design Airspeeds in EAS [knots]
VC_tas_kts = in.cruise_kt;          % Design cruise speed V_C [knots TAS] from 'in'
VC_eas_kts = tas_to_eas(VC_tas_kts);% Design cruise speed V_C [knots EAS] from 'in'
VD_eas_kts = 1.25 * VC_eas_kts;     % Design dive speed V_D [knots EAS]

% Aircraft under 50,000 lbs
n_limit_pos = min(3.8, max(2.5, 2.1 + 24000 / (W_lbs + 10000)));
n_limit_neg = -n_limit_pos * 0.4;   % Negative limit load factor

fprintf('\n--- V-n DIAGRAM ANALYSIS (PIPELINE INTEGRATED) ---\n');
fprintf('Aspect Ratio (AR): %.2f\n', AR);
fprintf('Positive Limit Load Factor (n_limit): %.4f g\n', n_limit_pos);

% --- 4. Key Maneuver Airspeeds (Eq. 11.2, in EAS) ---
VS_pos_eas_ms  = sqrt((2 * WS_SI) / (rho_SL * Cl_max));
VS_neg_eas_ms  = sqrt((2 * WS_SI) / (rho_SL * abs(Cl_min)));
VA_eas_ms      = VS_pos_eas_ms * sqrt(n_limit_pos);
VA_neg_eas_ms  = VS_neg_eas_ms * sqrt(abs(n_limit_neg));

VS_pos_eas_kts = VS_pos_eas_ms * ms_to_kts;
VA_eas_kts     = VA_eas_ms * ms_to_kts;
VA_neg_eas_kts = VA_neg_eas_ms * ms_to_kts;

% --- 5. DATCOM Lift-Curve Slope & Gust Helper Functions (Eqs. 11.4 - 11.7) ---
calc_Mach = @(V_eas_kts) eas_to_tas(V_eas_kts * kts_to_ms) ./ a_snd;
calc_beta = @(V_eas_kts) sqrt(1 - calc_Mach(V_eas_kts).^2);
calc_Cl_alpha = @(V_eas_kts) (2 * pi * AR) ./ ...
    (2 + sqrt(AR^2 .* (calc_beta(V_eas_kts) ./ kappa).^2 .* ...
    (1 + (tand(Lambda_c2)^2) ./ (calc_beta(V_eas_kts).^2)) + 4));

calc_Kg = @(Cl_a) (0.88 .* ((2 * WS_SI) ./ (rho * c_bar .* Cl_a * g))) ./ ...
                  (5.3 + ((2 * WS_SI) ./ (rho * c_bar .* Cl_a * g)));

calc_dn_gust = @(V_eas_kts, Ue) (calc_Kg(calc_Cl_alpha(V_eas_kts)) .* calc_Cl_alpha(V_eas_kts) .* Ue .* V_eas_kts) ./ (498 * WS_imp);

Ue_B = 66; % Rough air gust [ft/s]
Ue_C = 50; % Cruise gust [ft/s]
Ue_D = 25; % Dive gust [ft/s]

% --- 6. Find VB (Intersection of Stall Curve & Rough-Air Gust Line) ---
stall_n_func     = @(V_eas_kts) (rho_SL * (V_eas_kts * kts_to_ms).^2 * Cl_max) / (2 * WS_SI);
neg_stall_n_func = @(V_eas_kts) (rho_SL * (V_eas_kts * kts_to_ms).^2 * Cl_min) / (2 * WS_SI);
gust_B_func      = @(V_eas_kts) 1 + calc_dn_gust(V_eas_kts, Ue_B);

VB_eas_kts = fzero(@(V_eas) stall_n_func(V_eas) - gust_B_func(V_eas), [VS_pos_eas_kts, max(VA_eas_kts * 1.5, VC_eas_kts)]);

if VC_eas_kts < VB_eas_kts + 43
    warning('VC (%.1f kts EAS) is less than VB + 43 kts (%.1f kts EAS). Consider increasing VC.', VC_eas_kts, VB_eas_kts + 43);
end

fprintf('VB: %.1f kts EAS (%.1f kts TAS) | Cl_alpha: %.3f /rad\n', VB_eas_kts, eas_to_tas(VB_eas_kts), calc_Cl_alpha(VB_eas_kts));
fprintf('VC: %.1f kts EAS (%.1f kts TAS) | Cl_alpha: %.3f /rad\n', VC_eas_kts, eas_to_tas(VC_eas_kts), calc_Cl_alpha(VC_eas_kts));
fprintf('VD: %.1f kts EAS (%.1f kts TAS) | Cl_alpha: %.3f /rad\n', VD_eas_kts, eas_to_tas(VD_eas_kts), calc_Cl_alpha(VD_eas_kts));

n_gust_B_pos = 1 + calc_dn_gust(VB_eas_kts, Ue_B);
n_gust_B_neg = 1 - calc_dn_gust(VB_eas_kts, Ue_B);

n_gust_C_pos = 1 + calc_dn_gust(VC_eas_kts, Ue_C);
n_gust_C_neg = 1 - calc_dn_gust(VC_eas_kts, Ue_C);

n_gust_D_pos = 1 + calc_dn_gust(VD_eas_kts, Ue_D);
n_gust_D_neg = 1 - calc_dn_gust(VD_eas_kts, Ue_D);

% --- 7. Construct Maneuver Envelope Curves ---
V_pos_stall = linspace(0, VA_eas_kts, 100);
n_pos_stall = stall_n_func(V_pos_stall);

V_pos_top   = [VA_eas_kts, VD_eas_kts];
n_pos_top   = [n_limit_pos, n_limit_pos];

V_neg_stall = linspace(0, VA_neg_eas_kts, 100);
n_neg_stall = neg_stall_n_func(V_neg_stall);

V_neg_bot   = [VA_neg_eas_kts, VC_eas_kts, VD_eas_kts];
n_neg_bot   = [n_limit_neg, n_limit_neg, 0];

V_right     = [VD_eas_kts, VD_eas_kts];
n_right     = [0, n_limit_pos];

% --- 8. Plot 1: Maneuver and Straight Gust Envelopes with Legend ---
figure('Color', 'w', 'Position', [100, 100, 950, 620]);
hold on; grid on;

p_man = plot(V_pos_stall, n_pos_stall, 'b-', 'LineWidth', 2);
plot(V_pos_top, n_pos_top, 'b-', 'LineWidth', 2, 'HandleVisibility', 'off');
plot(V_neg_stall, n_neg_stall, 'b-', 'LineWidth', 2, 'HandleVisibility', 'off');
plot(V_neg_bot, n_neg_bot, 'b-', 'LineWidth', 2, 'HandleVisibility', 'off');
plot(V_right, n_right, 'b-', 'LineWidth', 2, 'HandleVisibility', 'off');

% Straight gust lines originating at (0, 1)
p_g66 = plot([0, VB_eas_kts], [1, n_gust_B_pos], 'r--', 'LineWidth', 1.6);
plot([0, VB_eas_kts], [1, n_gust_B_neg], 'r--', 'LineWidth', 1.6, 'HandleVisibility', 'off');

p_g50 = plot([0, VC_eas_kts], [1, n_gust_C_pos], '-.', 'Color', [0.85, 0.33, 0.10], 'LineWidth', 1.5);
plot([0, VC_eas_kts], [1, n_gust_C_neg], '-.', 'Color', [0.85, 0.33, 0.10], 'LineWidth', 1.5, 'HandleVisibility', 'off');

p_g25 = plot([0, VD_eas_kts], [1, n_gust_D_pos], 'm:', 'LineWidth', 1.6);
plot([0, VD_eas_kts], [1, n_gust_D_neg], 'm:', 'LineWidth', 1.6, 'HandleVisibility', 'off');

yline(0, 'k-', 'LineWidth', 0.8, 'HandleVisibility', 'off');
yline(1, 'k:', 'LineWidth', 0.8, 'HandleVisibility', 'off');

xline(VS_pos_eas_kts, '--k', sprintf('V_S = %.1f kts', VS_pos_eas_kts), 'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
xline(VA_eas_kts,     '--k', sprintf('V_A = %.1f kts', VA_eas_kts),     'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
xline(VB_eas_kts,     '--r', sprintf('V_B = %.1f kts', VB_eas_kts),     'LabelVerticalAlignment', 'top',    'HandleVisibility', 'off');
xline(VC_eas_kts,     '--k', sprintf('V_C = %.1f kts', VC_eas_kts),     'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
xline(VD_eas_kts,     '--k', sprintf('V_D = %.1f kts', VD_eas_kts),     'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');

ylim_low  = min([n_limit_neg * 1.2, n_gust_B_neg, n_gust_C_neg, n_gust_D_neg, -2.0]);
ylim_high = max([n_limit_pos, n_gust_B_pos, n_gust_C_pos, n_gust_D_pos]) + 0.8;

title(sprintf('V-n Diagram: Maneuver & Gust Envelopes (%.0f ft)', h_ft));
xlabel('Equivalent Airspeed, V_{EAS} (knots)');
ylabel('Load Factor, n');
xlim([0, VD_eas_kts * 1.15]);
ylim([ylim_low, ylim_high]);
legend([p_man, p_g66, p_g50, p_g25], ...
    {'Maneuver Envelope', 'Gust U_{de} = 66 ft/s (Rough Air, V_B)', 'Gust U_{de} = 50 ft/s (Cruise, V_C)', 'Gust U_{de} = 25 ft/s (Dive, V_D)'}, ...
    'Location', 'northwest');
hold off;

% --- 9. Plot 2: Convex Straight-Line Finished V-n Envelope ---
V_cand = [ ...
    0, 0; ...
    0, 1; ...
    VA_eas_kts, stall_n_func(VA_eas_kts); ...
    VA_eas_kts, n_limit_pos; ...
    VB_eas_kts, n_gust_B_pos; ...
    VC_eas_kts, n_gust_C_pos; ...
    VD_eas_kts, n_gust_D_pos; ...
    VD_eas_kts, n_limit_pos; ...
    VD_eas_kts, 0; ...
    VD_eas_kts, n_gust_D_neg; ...
    VC_eas_kts, n_gust_C_neg; ...
    VC_eas_kts, n_limit_neg; ...
    VA_neg_eas_kts, n_limit_neg; ...
    VA_neg_eas_kts, neg_stall_n_func(VA_neg_eas_kts) ...
    ];

k_hull = convhull(V_cand(:, 1), V_cand(:, 2));
V_hull = V_cand(k_hull, 1);
n_hull = V_cand(k_hull, 2);

figure('Color', 'w', 'Position', [140, 140, 950, 620]);
hold on; grid on;

plot(V_hull, n_hull, 'k-', 'LineWidth', 2.0, 'DisplayName', 'Finished V-n Envelope');
yline(0, 'k-', 'LineWidth', 0.8, 'HandleVisibility', 'off');

% Helper to get the upper hull load factor at a target speed without interp1
get_upper_hull_n = @(V_q) max([ ...
    n_hull(abs(V_hull - V_q) < 1e-6); ...
    arrayfun(@(i) interp1_segment(V_hull(i), n_hull(i), V_hull(i+1), n_hull(i+1), V_q), 1:(length(V_hull)-1))' ...
    ], [], 'omitnan');

n_VA_env = get_upper_hull_n(VA_eas_kts);
n_VB_env = get_upper_hull_n(VB_eas_kts);
n_VC_env = get_upper_hull_n(VC_eas_kts);
n_VD_env = get_upper_hull_n(VD_eas_kts);

plot([VA_eas_kts, VB_eas_kts, VC_eas_kts, VD_eas_kts], ...
    [n_VA_env,   n_VB_env,   n_VC_env,   n_VD_env], ...
    'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 5, 'HandleVisibility', 'off');

dy = 0.12;
text(VA_eas_kts, n_VA_env+dy, '  V_A', 'VerticalAlignment', 'bottom', 'FontWeight', 'bold', 'Color', 'blue');
text(VB_eas_kts, n_VB_env+dy, '  V_B', 'VerticalAlignment', 'bottom', 'FontWeight', 'bold', 'Color', 'blue');
text(VC_eas_kts, n_VC_env+dy, '  V_C', 'VerticalAlignment', 'bottom', 'FontWeight', 'bold', 'Color', 'blue');
text(VD_eas_kts, n_VD_env+dy, '  V_D', 'VerticalAlignment', 'bottom', 'FontWeight', 'bold', 'Color', 'blue');

title(sprintf('Finished V-n Diagram (%.0f ft)', h_ft));
xlabel('Equivalent Airspeed, V_{EAS} (knots)');
ylabel('Load Factor, n');
xlim([0, VD_eas_kts * 1.15]);
ylim([min(n_hull) - 0.5, max(n_hull) + 0.6]);
hold off;

function n_val = interp1_segment(x1, y1, x2, y2, xq)
if (x1 <= xq && xq <= x2) || (x2 <= xq && xq <= x1)
    if abs(x2 - x1) < 1e-9
        n_val = max(y1, y2);
    else
        n_val = y1 + (y2 - y1) * (xq - x1) / (x2 - x1);
    end
else
    n_val = NaN;
end
end