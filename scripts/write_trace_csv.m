function write_trace_csv(d,path)
T=table(d.t,d.mhat,d.trueMass,d.integratorNorm,'VariableNames',{'time_s','estimated_mass_kg','true_mass_kg','integrator_norm'});
fields={'q','dq','qr','dqr','ddqr','tau','disturbance','rawTorque'};
for k=1:numel(fields)
    for j=1:6, T.(sprintf('%s_%d',fields{k},j))=d.(fields{k})(:,j); end
end
writetable(T,path);
end
