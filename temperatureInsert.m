%% ========================================================================
%  MODEL TERMIC 0D RADIATIV-CONVECTIV PENTRU ZONA INSERTULUI (DR07)
%  ========================================================================
clear; clc;

% 1. DATE DE INTRARE GEOMETRICE ȘI TERMICE
D_ins    = 0.028;          % Diametru exterior insert [m] (21.6 mm)
L_exp    = 0.012;           % Lungime expusă insert [m] (35 mm)
A_tot    = pi * D_ins * L_exp; % Aria laterală de schimb termic [m^2]

d_disc   = 0.10;            % Distanța insert - disc de frână [m] (10 cm)
d_sol    = 0.20;            % Distanța insert - asfalt [m] (20 cm)
R_disc   = 0.12;            % Raza discului de frână [m] (Ø240 mm)

T_disc_C = 300;             % Temperatura discului de frână  [°C]
T_sol_C  = 50;              % Temperatura asfaltului [°C]
T_aer_C  = 35;              % Temperatura aerului ambiant [°C]

% Conversie în Kelvin
T_disc = T_disc_C + 273.15;
T_sol  = T_sol_C  + 273.15;
T_aer  = T_aer_C  + 273.15;

sigma  = 5.670374e-8;       % Constanta Stefan-Boltzmann [W/(m^2*K^4)]

% Emisivitatea suprafeței insertului:
% ~0.25 pentru Al 7075 sablat/mat; ~0.85 dacă este anodizat negru; ~0.05 cu folie aurie
eps_ins = 0.40;             

% Proprietăți aer la ~50°C (film temperature)
k_aer  = 0.028;             % Conductivitate termică aer [W/(m*K)]
nu_aer = 1.80e-5;           % Viscozitate cinematică aer [m^2/s]
alpha_aer = 2.54e-5;        % Difuzivitate termică aer [m^2/s]
Pr     = 0.71;              % Numărul Prandtl [-]
g      = 9.806;             % Accelerația gravitațională [m/s^2]

% 2. CALCULUL FACTORILOR DE FORMĂ (VIEW FACTORS)
F_ins_sol  = 0.50;                                              % Insert -> Asfalt
F_ins_disc = (1 / pi) * (R_disc^2 / (R_disc^2 + d_disc^2));     % Insert -> Disc frână
F_ins_amb  = 1 - F_ins_sol - F_ins_disc;                        % Insert -> Mediul ambiant

fprintf('Factori de forma: F_disc = %.3f | F_sol = %.3f | F_amb = %.3f\n\n', ...
    F_ins_disc, F_ins_sol, F_ins_amb);

% 3. FUNCȚIA DE FLUX RADIATIV NET [W]
Q_rad = @(T_K) eps_ins * sigma * A_tot * ( ...
    F_ins_disc * (T_disc^4 - T_K^4) + ...
    F_ins_sol  * (T_sol^4  - T_K^4) + ...
    F_ins_amb  * (T_aer^4  - T_K^4) );

% 4. SCENARIUL A: RULARE PE CIRCUIT (CONVECȚIE FORȚATĂ, v_aer = 15 m/s ~ 54 km/h)
v_aer = 5.0; % Viteza locală a aerului în zona roții [m/s]
Re_D  = (v_aer * D_ins) / nu_aer;
Nu_forced = 0.3 + (0.62 * Re_D^0.5 * Pr^(1/3)) / ((1 + (0.4/Pr)^(2/3))^0.25) * ...
            (1 + (Re_D / 282000)^(5/8))^(4/5);
h_forced  = (Nu_forced * k_aer) / D_ins;

eq_forced = @(T_K) Q_rad(T_K) - h_forced * A_tot * (T_K - T_aer);
T_ins_run_K = fzero(eq_forced, T_aer + 20);
T_ins_run_C = T_ins_run_K - 273.15;

% 5. SCENARIUL B: OPRIRE IMEDIATĂ DUPĂ FRÂNARE / HEAT SOAK (CONVECȚIE NATURALĂ)
% Coeficient h_nat variabil cu temperatura (corelația Morgan)
h_nat_func = @(T_K) (0.48 * ((g * (1/((T_K+T_aer)/2)) * max(0.1, T_K - T_aer) * D_ins^3) / ...
                    (nu_aer * alpha_aer))^0.25) * (k_aer / D_ins);

eq_heatsoak = @(T_K) Q_rad(T_K) - h_nat_func(T_K) * A_tot * (T_K - T_aer);
T_ins_soak_K = fzero(eq_heatsoak, T_aer + 40);
T_ins_soak_C = T_ins_soak_K - 273.15;

% 6. CALCULUL PRAGULUI MINIM Tg (CU MARJĂ DE SIGURANȚĂ DE 20°C)
deltaT_safety = 20;
Tg_min_req = T_ins_soak_C + deltaT_safety;

% 7. AFIȘARE REZULTATE
fprintf('=========================================================================\n');
fprintf('REZULTATE ANALIZĂ TERMICĂ RADIATIV-CONVECTIVĂ (T_disc = %d°C, T_sol = %d°C)\n', ...
    T_disc_C, T_sol_C);
fprintf('=========================================================================\n');
fprintf('1. Regim rulare (v_aer = %.1f m/s | h = %.1f W/m^2K):  T_insert = %.2f °C\n', ...
    v_aer, h_forced, T_ins_run_C);
fprintf('2. Regim Heat Soak (v_aer = 0 m/s | h = %.1f W/m^2K):  T_insert = %.2f °C\n', ...
    h_nat_func(T_ins_soak_K), T_ins_soak_C);
fprintf('-------------------------------------------------------------------------\n');
fprintf('>> Temperatura maximă de operare (T_op,max):  %.2f °C\n', T_ins_soak_C);
fprintf('>> Prag minim recomandat Tg (marjă +%d°C):    %.2f °C\n', deltaT_safety, Tg_min_req);
fprintf('=========================================================================\n');

% 8. GRAFIC SENSIBILITATE: TEMPERATURA INSERTULUI ÎN FUNCȚIE DE TEMPERATURA DISCULUI
T_disc_vec_C = 200:25:750;
T_soak_vec_C = zeros(size(T_disc_vec_C));
T_run_vec_C  = zeros(size(T_disc_vec_C));

for i = 1:length(T_disc_vec_C)
    Td_K = T_disc_vec_C(i) + 273.15;
    Q_r_i = @(T_K) eps_ins * sigma * A_tot * ( ...
        F_ins_disc * (Td_K^4 - T_K^4) + F_ins_sol * (T_sol^4 - T_K^4) + F_ins_amb * (T_aer^4 - T_K^4) );
    T_run_vec_C(i)  = fzero(@(T_K) Q_r_i(T_K) - h_forced * A_tot * (T_K - T_aer), T_aer + 20) - 273.15;
    T_soak_vec_C(i) = fzero(@(T_K) Q_r_i(T_K) - h_nat_func(T_K) * A_tot * (T_K - T_aer), T_aer + 40) - 273.15;
end

figure('Name', 'Analiză Termică Insert Suspensie', 'Color', 'w');
plot(T_disc_vec_C, T_soak_vec_C, 'r-', 'LineWidth', 2.2); hold on;
plot(T_disc_vec_C, T_run_vec_C,  'b--', 'LineWidth', 2.0);
yline(55, 'm:', 'LineWidth', 1.8);
yline(100, 'g-.', 'LineWidth', 1.8);
grid on; box on;
xlabel('Temperatura Discului de Frână [°C]', 'FontWeight', 'bold');
ylabel('Temperatura Zonei Insertului [°C]', 'FontWeight', 'bold');
title('Influența Temperaturii Discului de Frână asupra Lipiturii Insertului', 'FontWeight', 'bold');
legend({'Regim Heat Soak (Oprire după frânare)', 'Regim Rulare (Convecție forțată 15 m/s)', ...
        'Limită Tg Permabond ET5428 (~55°C)', 'Cerință Tg_{min} impusă (100°C)'}, ...
       'Location', 'northwest');