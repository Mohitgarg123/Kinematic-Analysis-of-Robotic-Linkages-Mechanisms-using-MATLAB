%% input 
in=input("input len:");
fr=input("frame len:");
fl=input("follower len:");
co=input("coupler len:");
initial_crank_angle=input("initial crank angle:");
initial_velocity_of_input=input("initial angular velocity of input: ");
initial_ang_accl=input("initial angular accelaration:");
k11=max(in,fl); %you may ignore this just defined for ease of calculation
hg1=min(in,fl); %you may ignore this just defined for ease of calculation
k22=max(co,fr);%you may ignore this just defined for ease of calculation
hg2=min(co,fr);%you may ignore this just defined for ease of calculation
maxof=max(k11,k22);%you may ignore this just defined for ease of calculation
minof=min(hg1,hg2);%you may ignore this just defined for ease of calculation
%% checking extreme points
is_non_mechanism_side_exreme_180_for_crank=-1;% -1 indicates that respective extreme conffiguration is not possible
is_mechanism_side_exreme_0_for_crank=-1;
if in+fr<co+fl
    is_non_mechanism_side_exreme_180_for_crank=1;
end

if co<fl+abs(in-fr) && fl<co+abs(in-fr)
    is_mechanism_side_exreme_0_for_crank=1;
end




if is_non_mechanism_side_exreme_180_for_crank==-1
extreme_180=acosd((fr*fr+in*in-((co+fl)*(co+fl)))/(2*in*fr));
end
if is_mechanism_side_exreme_0_for_crank==-1
    extreme_0_1=acosd((fr*fr+in*in-((co-fl)*(co-fl)))/(2*in*fr));
    extreme_0_2=acosd((fr*fr+((in+co)*(in+co))-fl*fl)/(2*fr*(in+co)));
    if isreal(extreme_0_2)
    extreme_0=max(extreme_0_2,extreme_0_1);
    else 
        extreme_0=extreme_0_1;
    end
end
%% setting domain of input link
if is_mechanism_side_exreme_0_for_crank==1 && is_non_mechanism_side_exreme_180_for_crank==1
  theta=initial_crank_angle:1:360+initial_crank_angle;
elseif is_mechanism_side_exreme_0_for_crank==-1 && is_non_mechanism_side_exreme_180_for_crank==1
    theta=extreme_0:1:360-extreme_0;
elseif is_mechanism_side_exreme_0_for_crank==1 && is_non_mechanism_side_exreme_180_for_crank==-1
    theta=360-extreme_180:1:extreme_180;
else
    theta=extreme_0:1:extreme_180;

end

%% ONLY FOR ROCKER CRANK
if (2*(maxof+minof)<in+fr+fl+co) && (co<in+abs(fl-fr)) && (in<co+abs(fl-fr)) && (fr+fl<in+co)
a11=sin(deg2rad(initial_crank_angle));           %you may ignore this just defined for ease of calculation
b11=cos(deg2rad(initial_crank_angle))-fr/in;         %you may ignore this just defined for ease of calculation
c11=(in*in+fr*fr+fl*fl-co*co)/(2*in*fl)-(fr*cos(deg2rad(initial_crank_angle))/fl);   %you may ignore this just defined for ease of calculation
mg11=sqrt(a11*a11+b11*b11-c11*c11)/(b11+c11);
t11=a11/(b11+c11)+mg11;
phi11=2*(atand(t11));

phi=phi11:1:360+phi11
for i=1:length(phi)
a(i)=sin(deg2rad(phi(i)));
b(i)=cos(deg2rad(phi(i)))+fr/fl;
c(i)=(in*in+fr*fr+fl*fl-co*co)/(2*in*fl)+(fr*cos(deg2rad(phi(i)))/in);
mg(i)=sqrt(a(i)*a(i)+b(i)*b(i)-c(i)*c(i))/(b(i)+c(i));
t1(i)=a(i)/(b(i)+c(i))+mg(i);
theta(i)=2*(atand(t1(i)));
a1(i)=sin(deg2rad(theta(i)));           %you may ignore this just defined for ease of calculation
b1(i)=cos(deg2rad(theta(i)))-fr/in;         %you may ignore this just defined for ease of calculation
c1(i)=(in*in+fr*fr+fl*fl-co*co)/(2*in*fl)-(fr*cos(deg2rad(theta(i)))/fl);   %you may ignore this just defined for ease of calculation
abc(i)=((a1(i)-(sqrt(a1(i)^2 + b1(i)^2 -c1(i)^2)))/(b1(i)+c1(i)));  %you may ignore this just defined for ease of calculation
psi2(i)=asind((in*sind(theta(i))-fl*2*abc(i)/(1+abc(i)^2))/co);
ox(i)=0;
oy(i)=0;
ax(i)=ox(i)+in*cos(deg2rad(theta(i)));
ay(i)=oy(i)+in*sin(deg2rad(theta(i)));
cx(i)=fr;
cy(i)=0;
bx(i)=ox(i)+fr+fl*cos(deg2rad(phi(i)));
by(i)=oy(i)+fl*sin(deg2rad(phi(i)));
[w3_of_coupler,w4_of_fl,v_of_confl,v_s_of_confl,v_of_conin,v_s_of_conin,accel_a_v,accel_a_s,alpha_of_coupler,alpha_of_follower,accl_fl_v,accl_fl_s]=velocity_analysis(in,co,theta(i),fl,fr,psi2(i),phi(i),initial_velocity_of_input,initial_ang_accl);
clf;
subplot(1,2,1);
followerlink=line([cx(i) bx(i)],[cy(i) by(i)],'color','c','linewidth',3);
couplerlink=line([ax(i) bx(i)],[ay(i) by(i)],'color','b','linewidth',3);
inputlink=line([ox(i) ax(i)],[oy(i) ay(i)],'color','m','linewidth',3);
hold on;
fixedlink=line([ox(i) cx(i)],[oy(i) cy(i)],'color','b','linewidth',3);

grid on;
axis equal;
d=max(fl,in);
axis([-(d+co) (d+co) -(d+co) (d+co)]);
subplot(1,2,2);
text(-15,20,"w of coupler:"+w3_of_coupler);
text(-15,15,"w of follower:"+w4_of_fl);
text(-15,10,"v1: "+v_of_confl(1)+"i +"+v_of_confl(2)+"j");%velocity of common point of coupler and follower %% here I am plotting three values of v1 which corresponds to velocity in x,y,z
text(-15,5,"s1: "+v_s_of_confl);%speed of common point of coupler and follower
text(-15,0,"v2: "+v_of_conin(1)+"i + "+v_of_conin(2)+"j");%velocity of common point of crank and coupler %%here I am plotting three values of v2 which corresponds to velocity in x,y,z
text(-15,-5,"s2: "+v_s_of_conin);%speed of common point of crank and coupler;
text(-15,-10,"a1: "+accel_a_v(1)+"i + "+accel_a_v(2)+"j");%accelration of commom point of coupler and crank in vector form
text(-15,-15,"a1_S: "+accel_a_s);%accelration of commom point of coupler and crank in scaler form
text(-15,-20,"a2: "+alpha_of_coupler);%alpha of coupler
text(-15,-25,"a3: "+alpha_of_follower);%alpha of follower
text(-15,-30,"a4: "+accl_fl_v(1)+"i + "+accl_fl_v(2)+"j");%accelration of commom point of coupler and follower in vector form
text(-15,-35,"a5: "+accl_fl_s);%accelration of commom point of coupler and follower in scaler form

hold on;

axis equal;
axis([-15 15 -35 20]); 
drawnow;

end


else
    %% only for crank rocker    and double crank
for i= 1:length(theta)   
a(i)=sin(deg2rad(theta(i)));
b(i)=cos(deg2rad(theta(i)))-fr/in;
c(i)=(in*in+fr*fr+fl*fl-co*co)/(2*in*fl)-(fr*cos(deg2rad(theta(i)))/fl);
abc(i)=((a(i)-(sqrt(a(i)^2 + b(i)^2 -c(i)^2)))/(b(i)+c(i)));
mg(i)=sqrt(a(i)*a(i)+b(i)*b(i)-c(i)*c(i))/(b(i)+c(i));
    if imag(mg(i))~=0
        fprintf("NON Grashoffian");
        break
       end 
t1(i)=a(i)/(b(i)+c(i))+mg(i);
t2(i)=a(i)/(b(i)+c(i))-mg(i);
%phi1(i)=2*(atand(t1(i)));
phi2(i)=2*(atand(t2(i)));
psi2(i)=asind((in*sind(theta(i))-fl*2*abc(i)/(1+abc(i)^2))/co);
ox(i)=0;
oy(i)=0;
ax(i)=ox(i)+in*cos(deg2rad(theta(i)));
ay(i)=oy(i)+in*sin(deg2rad(theta(i)));
cx(i)=fr;
cy(i)=0;
bx(i)=ox(i)+fr+fl*cos(deg2rad(phi2(i)));
by(i)=oy(i)+fl*sin(deg2rad(phi2(i)));
[w3_of_coupler,w4_of_fl,v_of_confl,v_s_of_confl,v_of_conin,v_s_of_conin,accel_a_v,accel_a_s,alpha_of_coupler,alpha_of_follower,accl_fl_v,accl_fl_s]=velocity_analysis(in,co,theta(i),fl,fr,psi2(i),phi2(i),initial_velocity_of_input,initial_ang_accl);
 %subplot1 %subplot1 %subplot1 %subplot1 %subplot1 %subplot1 %subplot1 %subplot1 %subplot1 %subplot1 %subplot1 
clf;
 subplot(1,2,1);
followerlink=line([cx(i) bx(i)],[cy(i) by(i)],'color','c','linewidth',3);

couplerlink=line([ax(i) bx(i)],[ay(i) by(i)],'color','b','linewidth',3);
% hold on;
inputlink=line([ox(i) ax(i)],[oy(i) ay(i)],'color','m','linewidth',3);
hold on;
fixedlink=line([ox(i) cx(i)],[oy(i) cy(i)],'color','b','linewidth',3);

grid on;
axis equal;
d=max(fl,in);
axis([-(d+co) (d+co) -(d+co) (d+co)]);
% subplot2 % subplot2% subplot2% subplot2% subplot2% subplot2% subplot2% subplot2% subplot2% subplot2% subplot2
subplot(1,2,2);
text(-15,20,"w of coupler:"+w3_of_coupler);
text(-15,15,"w of follower:"+w4_of_fl);
text(-15,10,"v1: "+v_of_confl(1)+"i +"+v_of_confl(2)+"j");%velocity of common point of coupler and follower %% here I am plotting three values of v1 which corresponds to velocity in x,y,z
text(-15,5,"s1: "+v_s_of_confl);%speed of common point of coupler and follower
text(-15,0,"v2: "+v_of_conin(1)+"i + "+v_of_conin(2)+"j");%velocity of common point of crank and coupler %%here I am plotting three values of v2 which corresponds to velocity in x,y,z
text(-15,-5,"s2: "+v_s_of_conin);%speed of common point of crank and coupler;
text(-15,-10,"a1: "+accel_a_v(1)+"i + "+accel_a_v(2)+"j");%accelration of commom point of coupler and crank in vector form
text(-15,-15,"a1_S: "+accel_a_s);%accelration of commom point of coupler and crank in scaler form
text(-15,-20,"a2: "+alpha_of_coupler);%alpha of coupler
text(-15,-25,"a3: "+alpha_of_follower);%alpha of follower
text(-15,-30,"a4: "+accl_fl_v(1)+"i + "+accl_fl_v(2)+"j");%accelration of commom point of coupler and follower in vector form
text(-15,-35,"a5: "+accl_fl_s);%accelration of commom point of coupler and follower in scaler form

hold on;

axis equal;
axis([-15 15 -35 20]); 
drawnow;
%plot([ax(i) ox(i)],[ay(i) oy(i)], 'LineWidth',3);


    end

%% section2 only for double rocker

if is_mechanism_side_exreme_0_for_crank==-1 && is_non_mechanism_side_exreme_180_for_crank==1
    alpha=extreme_0:1:360-extreme_0;
elseif is_mechanism_side_exreme_0_for_crank==1 && is_non_mechanism_side_exreme_180_for_crank==-1
    alpha=360-extreme_180:1/4:extreme_180;
elseif is_non_mechanism_side_exreme_180_for_crank==-1 && is_mechanism_side_exreme_0_for_crank==-1
    alpha=extreme_180:-1/3:extreme_0;
    end
if is_non_mechanism_side_exreme_180_for_crank==1 && is_mechanism_side_exreme_0_for_crank==1
    alpha=0;
        end

 for i= 1:length(alpha)

a(i)=sin(deg2rad(alpha(i)));
b(i)=cos(deg2rad(alpha(i)))-fr/in;
c(i)=(in*in+fr*fr+fl*fl-co*co)/(2*in*fl)-(fr*cos(deg2rad(alpha(i)))/fl);
abc(i)=((a(i)-(sqrt(a(i)^2 + b(i)^2 -c(i)^2)))/(b(i)+c(i)));
mg(i)=sqrt(a(i)*a(i)+b(i)*b(i)-c(i)*c(i))/(b(i)+c(i));
    if i~=1 && imag(mg(i))~=0
        break
      end
t1(i)=a(i)/(b(i)+c(i))+mg(i);
t2(i)=a(i)/(b(i)+c(i))-mg(i);
phi2(i)=2*(atand(t2(i)));
psi2(i)=asind((in*sind(alpha(i))-fl*2*abc(i)/(1+abc(i)^2))/co);
ox(i)=0;
oy(i)=0;
ax(i)=ox(i)+in*cos(deg2rad(alpha(i)));
ay(i)=oy(i)+in*sin(deg2rad(alpha(i)));
cx(i)=fr;
cy(i)=0;
bx(i)=ox(i)+fr+fl*cos(deg2rad(phi2(i)));
by(i)=oy(i)+fl*sin(deg2rad(phi2(i)));

[w3_of_coupler,w4_of_fl,v_of_confl,v_s_of_confl,v_of_conin,v_s_of_conin,accel_a_v,accel_a_s,alpha_of_coupler,alpha_of_follower,accl_fl_v,accl_fl_s]=velocity_analysis(in,co,theta(i),fl,fr,psi2(i),phi2(i),initial_velocity_of_input,initial_ang_accl);
clf;
subplot(1,2,1);
followerlink=line([cx(i) bx(i)],[cy(i) by(i)],'color','c','linewidth',3);
couplerlink=line([ax(i) bx(i)],[ay(i) by(i)],'color','b','linewidth',3);
inputlink=line([ox(i) ax(i)],[oy(i) ay(i)],'color','m','linewidth',1);
disp(a)
hold on;
fixedlink=line([ox(i) cx(i)],[oy(i) cy(i)],'color','b','linewidth',3);

grid on;
axis equal;
d=max(fl,in);
axis([-(d+co) (d+co) -(d+co) (d+co)]);
subplot(1,2,2);
text(-15,20,"w of coupler:"+w3_of_coupler);
text(-15,15,"w of follower:"+w4_of_fl);
text(-15,10,"v1: "+v_of_confl(1)+"i +"+v_of_confl(2)+"j");%velocity of common point of coupler and follower %% here I am plotting three values of v1 which corresponds to velocity in x,y,z
text(-15,5,"s1: "+v_s_of_confl);%speed of common point of coupler and follower
text(-15,0,"v2: "+v_of_conin(1)+"i + "+v_of_conin(2)+"j");%velocity of common point of crank and coupler %%here I am plotting three values of v2 which corresponds to velocity in x,y,z
text(-15,-5,"s2: "+v_s_of_conin);%speed of common point of crank and coupler;
text(-15,-10,"a1: "+accel_a_v(1)+"i + "+accel_a_v(2)+"j");%accelration of commom point of coupler and crank in vector form
text(-15,-15,"a1_S: "+accel_a_s);%accelration of commom point of coupler and crank in scaler form
text(-15,-20,"a2: "+alpha_of_coupler);%alpha of coupler
text(-15,-25,"a3: "+alpha_of_follower);%alpha of follower
text(-15,-30,"a4: "+accl_fl_v(1)+"i + "+accl_fl_v(2)+"j");%accelration of commom point of coupler and follower in vector form
text(-15,-35,"a5:"+accl_fl_s);%accelration of commom point of coupler and follower in scaler form
axis([-15 15 -35 20]);
hold on;

axis equal;

drawnow;
     end
end
