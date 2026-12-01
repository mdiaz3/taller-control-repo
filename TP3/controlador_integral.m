clear variables;
s = tf('s');
a=3.28; g=-18.65*pi/180;Ts=0.02; p_ref = 0.0;

P_servo = 127.5/(s^2+10.02*s+128.6);
P_carrito = g/(s*(s+a));
P = P_servo * P_carrito;
polos = pole(P);

% Matrices continuas aumentadas 
A = [0 1 0 0; 0 -a g 0; 0 0 0 1; 0 0 -128.6 -10.02];  
B = [0;0;0;127.5];  
C = [1 0 0 0; 0 0 1 0];  
D = zeros(2,1);

% Discretizacion
I = eye(4);
A_d = I + A*Ts;
B_d = B*Ts;
C_d = C;
D_d = D;

% Modelo aumentado: x_aug = [p; dp; tita; dtita; xi]
Cp = [1 0 0 0];                          % la salida que se integra: la posición
A_aug = [A_d, zeros(4,1); -Ts*Cp, 1];    % la última fila es xi[k+1] = xi[k] - Ts*p[k]
B_aug = [B_d; 0];                        % u no entra directamente en xi
B_ref = [zeros(4,1); Ts];                % p_ref entra solo por xi

rank(ctrb(A_aug, B_aug));             % debe dar 5

%% Matriz de ganancias
p_c = [-4.4+11.8i, -4.4-11.8i, -10.9, -2.77+0.7i,-2.77-0.7i];
%p_c = [-3+1i, -3-1i, -7, -5+4i, -5-4i]
K_aug = acker(A_aug, B_aug, exp(p_c*Ts));
K  = K_aug(1:4);                       % ganancias de los 4 estados
Ki = K_aug(5);                       % ganancia del integrador
disp(K_aug);

%% Verificar especificaciones
%K_aug_manual = [-230, -47, 1.3, 0.1, 265];
%K_aug_manual = [-34, -8, 0.11, 0.055, 28];
Acl = A_aug - B_aug*K_aug;               % lazo cerrado (con estado real, sin ruido)
sys = ss(Acl, B_ref, [1 0 0 0 0], 0, Ts);% entrada: p_ref, salida: p
info = stepinfo(sys);                    % escalón unitario
fprintf('Ts = %.2f s, sobrepico = %.1f %%\n', info.SettlingTime, info.Overshoot);
impulse(sys)

%K_manual =  K_aug_manual(1:4) ; 
%Ki_manual = K_aug_manual(5); 

%% Ld
% Polos del observador
p_obs_c = [-5 -7 -8 -9];
p_d = exp(p_obs_c*Ts);
L_d = place(A_d', C_d', p_d)';  

% %Impresión estilo Arduino
% print_rows('a', A_d);
% print_rows('b', B_d);
% print_rows('l', L_d);
% 
% function print_rows(name, M)
%     [r, c] = size(M);
%     for i = 1:r
%         items = cell(1, c);
%         for j = 1:c
%             if c == 1
%                 id = sprintf('%s%d', name, i);
%             else
%                 id = sprintf('%s%d%d', name, i, j);
%             end
%             items{j} = sprintf('%s = %.6g', id, M(i,j));
%         end
%         fprintf('const float %s;\n', strjoin(items, ', '));
%     end
%     fprintf('\n');
% end
                    


%% Guardar valores de simulink
t_inicio = 36; % Tiempo inicial en segundos
t_fin = 43;    % Tiempo final en segundos
Ts = 0.02;

idx_inicio = round(t_inicio / Ts) + 1;
idx_fin = round(t_fin / Ts) + 1;

variables = {'dpos', 'dpos_hat', 'dtita', 'dtita_hat', 'pos', 'pos_hat', 'tita', 'tita_hat', 'u'};

for i = 1:length(variables)
    nombre = variables{i};
    
    tiempo = out.(nombre).Time(idx_inicio:idx_fin);
    valor = squeeze(out.(nombre).Data(1, 1, idx_inicio:idx_fin));
    
    save([nombre '.mat'], 'tiempo', 'valor');
end