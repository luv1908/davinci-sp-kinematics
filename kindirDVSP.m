function m = kindirDVSP(q,p)
% cinematica diretta di posizione DaVinciSP

% calcolo angoli polso
q5 = acosd(p.a7/p.a5)+q(5);
q(6) = acosd(p.a4/p.a6)+180-q5;
q(7) = q(5)-acosd(p.a4/p.a6);

% trasformazioni relative
m.T10 = transDH(0,0,-90,q(1));
m.T21 = transDH(0,0,q(2),0);
m.T32 = transDH(-90,0,0,q(3));
m.T43 = transDH(90,0,-90+q(4),p.d4);
m.T54 = transDH(90,p.a4,q5,0);
m.T65 = transDH(0,p.a5,q(6),0);
m.T76 = transDH(0,p.a6,q(7),0);
m.T87 = transDH(-90,p.a7,q(8),p.d8);

% trasformazioni assolute
m.T1w = p.T0w*m.T10;
m.T2w = m.T1w*m.T21;
m.T3w = m.T2w*m.T32;
m.T4w = m.T3w*m.T43;
m.T5w = m.T4w*m.T54;
m.T6w = m.T5w*m.T65;
m.T7w = m.T6w*m.T76;
m.T8w = m.T7w*m.T87;
m.Ttw = m.T8w*p.Ttn;