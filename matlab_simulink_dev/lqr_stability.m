% Closed-loop stability check
Acl = Ad - Bd*K;

poles = eig(Acl);

disp('Closed-loop poles:');
disp(poles);

disp('Pole magnitudes:');
disp(abs(poles));

isStable = all(abs(poles) < 1);

fprintf('LQR closed-loop stable: %d\n', isStable);