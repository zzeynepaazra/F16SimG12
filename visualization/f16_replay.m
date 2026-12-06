function fig = f16_replay(t,x,speed,visible)
%F16_REPLAY Lightweight F16/world replay of ABSOLUTE plant states.
% t Nx1 seconds; x Nx12 in nlplant order (ft, rad, ft/s, rad/s).
% speed >0 playback multiplier; speed=Inf renders without pacing.
% visible='off' for automated rendering. Close window to stop.
if nargin < 3, speed = 1; end
if nargin < 4, visible = 'on'; end
validateattributes(t,{'double'},{'column','finite','real','nonempty'});
validateattributes(x,{'double'},{'2d','nrows',numel(t),'ncols',12,'finite','real'});
validateattributes(speed,{'double'},{'scalar','real','positive'});
assert(all(diff(t)>0),'F16:Time','Time must increase strictly.');
root = fileparts(mfilename('fullpath'));
data = load(fullfile(root,'assets','f16_3d_model.mat'),'Model3D');
parts = [stripControls(data.Model3D.Aircraft(:)), stripControls(data.Model3D.Control(:))];
% Supplied mesh has nose toward -X and dorsal fin toward +Z.
% Rotate 180 deg about Y to body forward/right/down; scale to 30 ft span.
v = vertcat(parts.stl_data); vertices = vertcat(v.vertices);
meshScale = 30/(max(vertices(:,2))-min(vertices(:,2)));
center = (max(vertices)+min(vertices))/2;
fig = figure('Name','F-16 flight replay','Color',[0.68 0.84 0.96],...
    'Visible',visible,'Position',[100 100 1100 700]);
ax = axes('Parent',fig); hold(ax,'on'); axis(ax,'equal'); axis(ax,'off');
xlabel(ax,'East (ft)'); ylabel(ax,'North (ft)'); zlabel(ax,'Altitude (ft)');
set(ax,'Color',[0.68 0.84 0.96],'Projection','perspective');
span = max(30000,max(max(x(:,1:2))-min(x(:,1:2)))+1000);
east = mean(x(:,2)); north = mean(x(:,1));
[gE,gN] = meshgrid(linspace(east-span,east+span,45),linspace(north-span,north+span,45));
surf(ax,gE,gN,zeros(size(gE)),'FaceColor',[0.36 0.53 0.29],...
    'EdgeColor',[0.42 0.59 0.35]);
patch(ax,[-75 75 75 -75],[-3000 -3000 3000 3000],ones(1,4),...
    [0.22 0.24 0.26],'EdgeColor','none');
for n = -2800:400:2800
    plot3(ax,[0 0],[n n+200],[2 2],'w-','LineWidth',2);
end
plot3(ax,x(:,2),x(:,1),x(:,3),'Color',[0.95 0.55 0.1],'LineWidth',1);
body = hgtransform('Parent',ax);
for k = 1:numel(parts)
    vv = (parts(k).stl_data.vertices-center).*[-1 1 -1]*meshScale;
    patch('Parent',body,'Faces',parts(k).stl_data.faces,'Vertices',vv,...
        'FaceColor',parts(k).color,'EdgeColor','none','FaceLighting','gouraud');
end
light(ax,'Position',[1 -1 2]); material(ax,'dull');
set(ax,'Clipping','off'); zlim(ax,[-100 max(x(:,3))+2000]);
label = annotation(fig,'textbox',[0.02 0.92 0.95 0.06],'EdgeColor','none','FontSize',13,'FontWeight','bold');
% Decimate drawing only: never feed graphics timing into the simulation.
indices = unique([1;find(diff(floor((t-t(1))*30/max(1,min(speed,1e6)))))+1;numel(t)]);
clockStart = tic;
for k = indices'
    if ~isgraphics(fig), return; end
    phi=x(k,4); theta=x(k,5); psi=x(k,6);
    Rz=[cos(psi) -sin(psi) 0;sin(psi) cos(psi) 0;0 0 1];
    Ry=[cos(theta) 0 sin(theta);0 1 0;-sin(theta) 0 cos(theta)];
    Rx=[1 0 0;0 cos(phi) -sin(phi);0 sin(phi) cos(phi)];
    % Body -> NED -> east,north,up.
    R=[0 1 0;1 0 0;0 0 -1]*Rz*Ry*Rx;
    pos=[x(k,2);x(k,1);x(k,3)];
    set(body,'Matrix',[R pos;0 0 0 1]);
    campos(ax,(pos+R*[-900;450;-350])'); camtarget(ax,pos');
    camup(ax,[0 0 1]); camva(ax,15);
    set(label,'String',sprintf('t %.1f s | V %.1f ft/s | h %.1f ft | bank %.1f deg',...
        t(k),x(k,7),x(k,3),rad2deg(phi)));
    drawnow;
    if isfinite(speed), pause(max(0,(t(k)-t(1))/speed-toc(clockStart))); end
end
end
function parts = stripControls(controls)
% Keep surfaces rigid in this replay; no deflection data is required.
parts = struct('model',{},'color',{},'alpha',{},'stl_data',{});
for k=1:numel(controls)
    parts(k).model=controls(k).model;
    parts(k).color=controls(k).color;
    parts(k).alpha=1;
    parts(k).stl_data=controls(k).stl_data;
end
end






