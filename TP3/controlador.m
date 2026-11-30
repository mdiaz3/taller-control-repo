clear variables;
s = tf('s');
a=3.28; g=-18.65*pi/180;Ts=0.02; p_ref = 0.05;

P_servo = 127.5/(s^2+10.02*s+128.6);
P_carrito = g/(s*(s+a));
P = P_servo * P_carrito;
polos = pole(P);

% Matrices continuas
A = [0 1 0 0; 0 -a g 0; 0 0 0 1; 0 0 -128.6 -10.02];  
B = [0;0;0;127.5];  
C = [1 0 0 0; 0 0 1 0];  
D = zeros(2,1);

%% Controlabilidad
rank(ctrb(A,B))                      % debe dar 4

%% Discretización exacta
I = eye(4);
A_d = I + A*Ts;
B_d = B*Ts;
C_d = C;
D_d = D;

%% Diseño de K (polos continuos -> discretos)
p_ctl_c = [-1+4.7j, -1-4.7j, -28, -8]*1.1;    % punto de partida, a ajustar
p_ctl_d = exp(p_ctl_c*Ts);
K = place(A_d, B_d, p_ctl_d);        % 1x4
disp(K)
disp(abs(eig(A_d - B_d*K))')         % todos < 1

%% Ld
% Polos del observador
p_obs_c = [-4 -7 -9 -10];
p_d = exp(p_obs_c*Ts);
L_d = place(A_d', C_d', p_d)';

%% Guardar valores de simulink
% t_inicio = 1; % Tiempo inicial en segundos
% t_fin = 9;    % Tiempo final en segundos
% Ts = 0.02;
% 
% idx_inicio = round(t_inicio / Ts) + 1;
% idx_fin = round(t_fin / Ts) + 1;
% 
% variables = {'dpos', 'dpos_hat', 'dtita', 'dtita_hat', 'pos', 'pos_hat', 'tita', 'tita_hat', 'u'};
% 
% for i = 1:length(variables)
%     nombre = variables{i};
%     
%     tiempo = out.(nombre).Time(idx_inicio:idx_fin);
%     valor = squeeze(out.(nombre).Data(1, 1, idx_inicio:idx_fin));
%     
%     save([nombre '.mat'], 'tiempo', 'valor');
% end
