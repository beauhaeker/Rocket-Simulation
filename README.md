Source code for 6DOF flight simulation used for development of actively controlled rocket for Senior Design Project. Will not build as is. State estimation MEKF and control code have been omitted due to ITAR/EAR. 

Body aerodynamics are approximated as linear and quadratic functions fitted to empirical data of NACA Research Memorandum L57F25. The proportions of the flight article matched those of the NACA test article for a nose/body radius ratio of 3.31

Fin aerodynamics are approximated using the same relations used by OpenRocket modified to account for the effects of roll rate on local angle of attack. It was found through flight testing that these relations overestimate the fin's control authority especially at high roll rates. The current plan is to correct this by implementing a Vortex/Doublet Lattice solver to more accurately model the fins.
