
%% ==========================================
% IDENTIFICATION BLACK-BOX BALLE / VENTILATEUR
% ===========================================

clearvars -except Data DataCommands Ts time

%% 1. Extraction des données

xb = Data(:,1);
omega = Data(:,2);

xb = xb(:);
omega = omega(:);
time = time(:);

%% 2. Choix de la zone d'identification

% A ADAPTER selon tes acquisitions
i_start = 1000;
i_end = length(time);

t = time(i_start:i_end);
xb = xb(i_start:i_end);
omega = omega(i_start:i_end);

% Remise du temps à zéro
t = t-t(1);

%% 3. Calcul des offsets

N = 100;

omega_offset = mean(omega(1:N));
xb_offset = mean(xb(1:N));

omega_id = omega-omega_offset;
xb_id = xb-xb_offset;

%% 4. Création des données d'identification

data_id = iddata(xb_id,omega_id,Ts);

%% 5. Identification des modèles

% Modèle 1 : premier ordre classique
sys1 = tfest(data_id,1,0);

% Modèle 2 : intégrateur + un pôle
sys2 = tfest(data_id,2,0,0);

% Modèle 3 : intégrateur + deux pôles
sys3 = tfest(data_id,3,0,0);

%% 6. Comparaison des fonctions de transfert

disp('MODELE 1 : Premier ordre');
tf(sys1)

disp('MODELE 2 : Integrateur + premier ordre');
tf(sys2)

disp('MODELE 3 : Integrateur + deux poles');
tf(sys3)

%% 7. Simulation des modèles

y1 = lsim(sys1,omega_id,t);
y2 = lsim(sys2,omega_id,t);
y3 = lsim(sys3,omega_id,t);

%% 8. Comparaison graphique

figure;

plot(t,xb_id,'k','LineWidth',1.8);
hold on;

plot(t,y1,'r--','LineWidth',1.4);
plot(t,y2,'b-.','LineWidth',1.4);
plot(t,y3,'g:','LineWidth',1.8);

grid on;

xlabel('Temps (s)');
ylabel('Position de la balle');
legend('Mesure réelle','M1 : Premier ordre',...
       'M2 : Intégrateur + 1 pôle',...
       'M3 : Intégrateur + 2 pôles');

title('Comparaison des modèles identifies');

%% 9. Calcul des FIT

FIT1 = 100*(1-norm(xb_id-y1)/norm(xb_id-mean(xb_id)));
FIT2 = 100*(1-norm(xb_id-y2)/norm(xb_id-mean(xb_id)));
FIT3 = 100*(1-norm(xb_id-y3)/norm(xb_id-mean(xb_id)));

fprintf('\n===== RESULTATS =====\n');
fprintf('FIT modele 1 = %.2f %%\n',FIT1);
fprintf('FIT modele 2 = %.2f %%\n',FIT2);
fprintf('FIT modele 3 = %.2f %%\n',FIT3);

%% 10. Comparaison des résidus

figure;

subplot(3,1,1);
plot(t,xb_id-y1);
title('Résidus modèle 1');
grid on;

subplot(3,1,2);
plot(t,xb_id-y2);
title('Résidus modèle 2');
grid on;

subplot(3,1,3);
plot(t,xb_id-y3);
title('Résidus modèle 3');
grid on;
%% 11. Affichage des fonctions de transfert

G1 = tf(sys1);

disp('===== FONCTIONS DE TRANSFERT IDENTIFIEES =====');

disp('G1(s) = ');
G1

