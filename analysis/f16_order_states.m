function sys = f16_order_states(sys)
%F16_ORDER_STATES Normalize Simulink's release-dependent state ordering.
names = {'npos','epos','h','phi','theta','psi','Vt','alpha','beta','p','q','r',...
    'thrust_state','elevator_state','aileron_state','rudder_state'};
[found,idx] = ismember(names,sys.StateName);
assert(all(found),'F16:StateNames','Unexpected Simulink state names; inspect sys.StateName.');
idx = [idx(:);setdiff((1:numel(sys.StateName))',idx(:),'stable')];
sys = ss(sys.A(idx,idx),sys.B(idx,:),sys.C(:,idx),sys.D,...
    'StateName',sys.StateName(idx),'InputName',sys.InputName,'OutputName',sys.OutputName);
end
