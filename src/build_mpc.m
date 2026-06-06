%% build_mpc.m — Створення MPC-контролера для системи керування грохоченням
% 
% * ITEM1
% * ITEM2
% 
%  Розділ 3 дисертації. Об'єкт — три передавальні функції з Розділу 2 (п. 2.3).
%
%  Конфігурація MIMO:
%    Керуючі впливи (MV):       f_вібр, A, Q_води
%    Керовані виходи (OV):      η (ефективність), ρ (щільність)
%    Вимірюване збурення (MD):  d̂ (прогноз HGA-LSTM, порт md)
%
%  Робоча точка (з п. 2.4 Розділу 2):
%    U₀ = [f₀; A₀; Q₀; d̂₀] = [18 Гц; 4 мм; 30 м³/год; 0]
%    Y₀ = [η₀; ρ₀]        = [80%; 1,5 т/м³]
%  Передавальні функції W₁–W₃ описують ВІДХИЛЕННЯ від робочої точки
%  (модель у деваційних змінних), тому Nominal.U/Y задаються явно,
%  а Nominal.DX = 0 (усталений режим: dx/dt = 0).
%
%  Запуск:  >> build_mpc
%  Результат: об'єкт mpcobj у Workspace -> блок MPC Controller у Simulink.
%
%  Автори: Моісейченко В.В., Савицький О.І.
%          Криворізький національний університет, 2026

clear; clc;

%% 0. Параметри коректора грохочуваності (для Розділу 3, п. 3.7)
% Адитивний коректор втрати ефективності через швидкість потоку матеріалу.
% Параметри виносяться в Workspace, щоб MATLAB Function-блок у Simulink
% міг їх читати без правки коду блока.

%v_crit  = 0.30;    % характеристична швидкість потоку, м/с (Karra 1979)
v_crit  = 1.0;
C_trans = 1.8;     % коефіцієнт транспорту матеріалу (емпіричний, Derrick)
beta_op = 40.9;    % робочий кут ексцентрика, ° (Chi et al. 2021)

%% 1. Передавальні функції каналів (з Розділу 2, табл. 2.3)
s = tf('s');

W1 = 1.85 * exp(-6.0*s) / (42.8*s + 1);                               % f -> η
W2 = 2.42 * exp(-18.0*s) / ((33.5*s + 1)*(5.4*s + 1));                % A -> η
W3 = -12.51 * exp(-4.0*s) / (19.2*s + 1);                             % Q -> ρ

%% 2. Канал впливу збурення d̂ на виходи (приймається — уточнюється на реальних даних)
Wd_eta = 0.5 * exp(-8.0*s) / (30.0*s + 1);
Wd_rho = tf(0);

%% 3. MIMO-модель об'єкта
%  Входи  (4): [ f , A , Q , d̂ ]    Виходи (2): [ η , ρ ]
G = [ W1 ,  W2 ,  tf(0) , Wd_eta ;
      tf(0), tf(0),  W3  , Wd_rho ];

G.InputName  = {'f_vibr','A','Q_water','d_hat'};
G.OutputName = {'eta','rho'};

% Призначення типів сигналів MPC
G = setmpcsignals(G, 'MV', [1 2 3], 'MD', 4);

%% 4. Дискретизація + перетворення у state-space
% (state-space потрібен для задання Nominal.X і Nominal.DX)
Ts = 5;
Gd  = c2d(G, Ts);
Gss = absorbDelay(ss(Gd));     % поглинаємо запізнення у стани

nx = size(Gss.A, 1);            % розмірність вектора станів
fprintf('Кількість станів об''єкта: %d\n', nx);

%% 5. Створення MPC
p = 20;                         % горизонт прогнозу  (= 100 с)
m = 3;                          % горизонт керування

mpcobj = mpc(Gss, Ts, p, m);

%% 6. РОБОЧА ТОЧКА (Шлях А: повна специфікація Nominal)
% Робоча точка з п. 2.4: усталений режим грохота Derrick Stack Sizer.
% Модель деваційна -> X у робочій точці = 0, DX = 0 (усталений).
% Nominal.U/Y зміщують абсолютні сигнали в/із моделі автоматично.

mpcobj.Model.Nominal.U  = [18; 4; 30; 0];      % f₀, A₀, Q₀, d̂₀
mpcobj.Model.Nominal.Y  = [80; 1.5];           % η₀, ρ₀
mpcobj.Model.Nominal.X  = zeros(nx, 1);        % деваційні стани = 0
mpcobj.Model.Nominal.DX = zeros(nx, 1);        % усталений режим: dx/dt = 0

%% 7. Обмеження на керуючі впливи (з п. 2.6.4)
mpcobj.MV(1).Min = 12; mpcobj.MV(1).Max = 25;  mpcobj.MV(1).RateMin = -2.5; mpcobj.MV(1).RateMax = 2.5;
mpcobj.MV(2).Min = 2;  mpcobj.MV(2).Max = 8;   mpcobj.MV(2).RateMin = -1.0; mpcobj.MV(2).RateMax = 1.0;
mpcobj.MV(3).Min = 5;  mpcobj.MV(3).Max = 60;  mpcobj.MV(3).RateMin = -5.0; mpcobj.MV(3).RateMax = 5.0;

%% 8. Масштабні множники (Scale Factors) — для добре обумовленої задачі QP
% MathWorks рекомендує масштабувати під розмах сигналу (max - min).
mpcobj.MV(1).ScaleFactor = 25 - 12;     % 13 Гц
mpcobj.MV(2).ScaleFactor = 8 - 2;       % 6 мм
mpcobj.MV(3).ScaleFactor = 60 - 5;      % 55 м³/год
mpcobj.OV(1).ScaleFactor = 30;          % η, очікуваний розмах ±15 п.п.
mpcobj.OV(2).ScaleFactor = 1.0;         % ρ, очікуваний розмах ±0,5 т/м³

%% 9. Вагові коефіцієнти (після масштабування — пріоритети чіткіші)
mpcobj.Weights.OutputVariables          = [1.0  0.3];
mpcobj.Weights.ManipulatedVariables     = [0    0    0];
mpcobj.Weights.ManipulatedVariablesRate = [0.1  0.1  0.1];

%% 10. Перевірка
disp('=== MPC-контролер створено ===');
mpcobj
disp('Nominal:');
disp(mpcobj.Model.Nominal);
disp('Готово. Об''єкт mpcobj у Workspace -> вкажіть його у блоці MPC Controller.');
