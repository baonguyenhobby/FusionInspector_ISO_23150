"""ISO 23150 column definitions of the inspector tables (same as in export_inspector2.py)."""
PMOI_COLS=[('A.2.2','Object ID',''),('A.2.1','Existence probability – object level','%'),('A.2.4','Age','s'),('A.2.5','Number of valid observations',''),
 ('A.2.9','Measurement status – object level',''),('A.2.10','Tracking motion model',''),('A.2.12','Potentially moving object classification type',''),
 ('A.2.13','Classification type – confidence','%'),('A.2.14','Reference point',''),('A.2.15[0]','Position x','m'),('A.2.15[1]','Position y','m'),('A.2.15[2]','Position z','m'),
 ('A.2.16[0]','Position x – error σ','m'),('A.2.16[1]','Position y – error σ','m'),('A.2.17[0]','Orientation yaw','rad'),('A.2.20[0]','Bounding box length','m'),
 ('A.2.20[1]','Bounding box width','m'),('A.2.20[2]','Bounding box height','m'),('A.2.24[0]','Velocity x (over ground)','m/s'),('A.2.24[1]','Velocity y (over ground)','m/s'),
 ('A.2.25[0]','Velocity x – error σ','m/s'),('A.2.25[1]','Velocity y – error σ','m/s'),('A.2.32','Movement status',''),('A.1.5.2','Time stamp – measurement','s'),
 ('A.1.5.1','Time stamp – prediction','s'),('debug','Contributing sensors (last 0.5 s)','')]
RDI_COLS=[('A.1.6.1','Cycle (50 ms)',''),('A.1.4','Sensor ID',''),('A.1.6.1','Sensor cycle counter',''),('A.1.5.2','Time stamp – measurement','s'),('A.4.2','Detection ID',''),
 ('A.4.3','Object ID reference – detection level',''),('A.4.1','Existence probability – detection level','%'),('A.4.17[0]','Radial distance','m'),('A.4.17[1]','Azimuth','rad'),
 ('A.4.17[2]','Elevation','rad'),('A.4.18[0]','Radial distance – error σ','m'),('A.4.18[1]','Azimuth – error σ','rad'),('A.4.19','Relative velocity {radial distance}','m/s'),
 ('A.4.20','Relative velocity – error σ','m/s'),('A.4.6','Radar cross section','dB m²'),('A.4.12','Detection ambiguity probability','%'),
 ('derived','x vehicle','m'),('derived','y vehicle','m'),('nuScenes','Radial velocity over ground','m/s')]
CDI_COLS=[('A.1.6.1','Cycle (50 ms)',''),('A.1.4','Sensor ID',''),('A.1.6.1','Sensor cycle counter',''),('A.1.5.2','Time stamp – measurement','s'),('A.4.2','Detection ID',''),
 ('A.4.3','Object ID reference – detection level',''),('A.4.1','Existence probability – detection level','%'),('A.4.17[0]','Radial distance (flat-ground estimate)','m'),
 ('A.4.17[1]','Azimuth','rad'),('A.4.17[2]','Elevation','rad'),('A.4.18[0]','Radial distance – error σ','m'),('A.4.18[1]','Azimuth – error σ','rad'),('A.4.18[2]','Elevation – error σ','rad'),
 ('A.4.36[0]','Extent azimuth','rad'),('A.4.36[1]','Extent elevation','rad'),('A.4.14','Number of valid detection classifications',''),('A.4.15','Detection classification type',''),
 ('A.4.16','Detection classification type – confidence','%'),('debug','bbox u0','px'),('debug','bbox v0','px'),('debug','bbox u1','px'),('debug','bbox v1','px')]
