# Sources and licenses

## Licenses at a glance

| Part of this repository | License | Copyright |
|---|---|---|
| Program, vehicles, scenarios, viewer, packages for ROS 2 and Gazebo, tools, examples, manual, pictures and videos | [MIT](LICENSE) | 2026 Ismail Hakki Celik |
| Text and figures of the book and the guide | [CC BY 4.0](book/LICENSE.md) | 2026 İsmail Hakkı Çelik |
| Models and functions written after files of the Marine Systems Simulator | [MIT](#license-of-the-marine-systems-simulator) | 2004 Thor I. Fossen |
| Numbers of the drone X500 | [BSD 3-Clause](#license-of-px4-gazebo-models) | 2022 PX4 Autopilot for Drones |
| Numbers of the mooring lines | [BSD 3-Clause](#license-of-moorpy) | 2021 Alliance for Sustainable Energy, LLC |
| Numbers of RexROV 2, of the fins of LAUV Marie, of the drone Firefly and of the friction of mooring lines | [Apache License 2.0](licenses/Apache-2.0.txt) | the authors in the table below |
| Numbers of the aircraft Skywalker X8 | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) | the authors of the paper in the table below |
| KaTeX in `book/tools/katex`, only for the book | [MIT](book/tools/katex/LICENSE) | 2013-2020 Khan Academy and other contributors |
| Maps and magnetic field | public domain in the United States | NOAA, see below |

*Published values* in the tables below means that we took numbers from a paper, a report or a data sheet and named it. No text and no figure of it is in this repository.

## Models and code

| Used for | Source | License |
|---|---|---|
| `otter.m` with its Capytaine results (`otter_55kg.mat`, `otter_80kg.mat`), `otter_legacy.m`, `remus100.m`, `container.m`, `clarke83.m`, `waveresponse345.m`, `ALOSpsi.m`, wave spectra, `blendermann94.m`, `blueROV2.m`, `blueROV2Heavy.m`, `lauvMarie.m`, `eelume.m`, `surveyUSV.m`, `northernClipper.m`, `skywalkerX8.m`, and the controllers in the `SIM` files of these vehicles | Marine Systems Simulator, T. I. Fossen, state of 25 December 2026, commit 801cd77, https://github.com/cybergalactic/MSS | MIT |
| `osv.m`, drift forces of the S175 and the supply vessel (`s175.mat`, `supply.mat`) | Marine Systems Simulator, T. I. Fossen and T. Perez, state of 20 November 2025 | MIT |
| BlueROV2 Heavy, first parameter set | C.-J. Wu, 6-DoF Modelling and Control of a Remotely Operated Vehicle, Flinders University, 2018 | published values |
| BlueROV2 Heavy, second parameter set | M. von Benzon et al., J. Mar. Sci. Eng. 2022, 10, 1898, doi:10.3390/jmse10121898 | published values, paper CC BY 4.0 |
| Container ship | K. Son and K. Nomoto, 1981, and the shaft of `container.m` | published values |
| BlueROV2 with six thrusters: thrust and speed | data sheet of Blue Robotics, https://cdn.robotshop.com/media/B/Blu/RB-Blu-46/pdf/bluerov2-datasheet.pdf | published values |
| RexROV 2 | package `rexrov2` of the UUV Simulator, https://github.com/uuvsimulator/rexrov2, Copyright (c) 2016 The UUV Simulator Authors; M. M. M. Manhaes et al., OCEANS 2016, doi:10.1109/OCEANS.2016.7761080; V. Berg, master thesis, NTNU, 2012, https://brage.bibsys.no/xmlui/handle/11250/238170. We took the numbers and changed the signs of the axes | Apache License 2.0 |
| LAUV Marie: fins | `lauv_gazebo`, https://github.com/uuvsimulator/lauv_gazebo; A. Sousa et al., IFAC Proceedings Volumes 45(5), 2012; J. E. da Silva et al., MMAR 2007. Size and speed: https://www.ntnu.edu/aur-lab/lauv-marie | Apache License 2.0 |
| Northern Clipper | T. I. Fossen, S. I. Sagatun and A. J. Sorensen, Identification of dynamically positioned ships, 1996 | published values |
| Eelume | method: H. M. Schmidt-Didlaukies, A. J. Sorensen and K. Y. Pettersen, 2018; controller of the joints: J. Tan, K. Liu and G. Turk, IEEE Computer Graphics and Applications 31(4), 2011 | published method, own code |
| NIVALIS | hull design of Ismail Hakki Celik, points in `tools/blender/nivalis.json` | MIT, part of this project |
| ARTEMIS 56 | hull design of Ismail Hakki Celik, drawn by `tools/blender/artemis.py` | MIT, part of this project |
| Drone X500 | models `x500` and `x500_base` of https://github.com/PX4/PX4-gazebo-models, Copyright (c) 2022, PX4 Autopilot for Drones; data of the kit from https://docs.holybro.com. We took the numbers | BSD 3-Clause, see below |
| Drone Firefly, rotor model | RotorS, https://github.com/ethz-asl/rotors_simulator, ETH Zurich, Autonomous Systems Lab; F. Furrer, M. Burri, M. Achtelik and R. Siegwart, 2016. We took the numbers and wrote the equations again | Apache License 2.0 |
| Aircraft Skywalker X8 | B. Low-Hansen, R. Hann, K. Gryte, T. A. Johansen and C. Deiler, CEAS Aeronautical Journal 16, 501-523, 2025, doi:10.1007/s13272-025-00816-3 | CC BY 4.0 |
| Wind turbine: dimensions, blades, airfoils, generator, controller | J. Jonkman, S. Butterfield, W. Musial and G. Scott, Definition of a 5-MW Reference Wind Turbine for Offshore System Development, NREL/TP-500-38060, 2009, doi:10.2172/947422 | published values |
| Platform `oc3_hywind`, tower and controller for floating platforms | J. Jonkman, Definition of the Floating System for Phase IV of OC3, NREL/TP-500-47535, 2010, doi:10.2172/979456 | published values |
| Platform `oc4_semi` | A. Robertson et al., Definition of the Semisubmersible Floating System for Phase II of OC4, NREL/TP-5000-60601, 2014 | published values |
| Platform `issc_tlp` | X. Xu, N. Wei and W. Yao, Water 14(3), 283, 2022, doi:10.3390/w14030283; J. Yu et al., Energies 13(15), 3991, 2020, doi:10.3390/en13153991 | published values, both papers CC BY 4.0 |
| Platform `drilling_semi` | C. H. Kim and F. Chou, Motions of a semi-submersible drilling platform in head seas, SIT-OE-71-8, Stevens Institute of Technology, 1971, https://repository.library.noaa.gov/view/noaa/38374 | published values |
| Mooring lines: weight, stiffness and strength from material and thickness | MoorPy, https://github.com/NREL/MoorPy, National Renewable Energy Laboratory. We took the numbers | BSD 3-Clause, see below |
| Mooring lines: friction and drag that a file does not name | input file `OC3_Hywind` for MoorDyn in the tests of OpenFAST, https://github.com/OpenFAST/r-test. We took the numbers | Apache License 2.0 |

## Formulas of the sea

| Part | Source |
|---|---|
| Loss of thrust near the surface | O. Smogeli, doctoral thesis, NTNU, 2006, eq. 2.75, after Minsaas et al. 1983 |
| Whitecap coverage | E. C. Monahan and I. O'Muircheartaigh, 1980 |
| Decay of foam | A. H. Callaghan et al., J. Geophys. Res., 2012 |
| Breaking limit | X. Barthelemy et al., 2018, https://arxiv.org/pdf/1911.06896 |
| Roller of a breaking wave | I. A. Svendsen, 1984, after J. H. Duncan, 1981 |
| Underwater sound | D. E. Lucani et al., https://arxiv.org/abs/0801.0426 |
| Waves behind breakwaters | Y. Goda, T. Takayama and Y. Suzuki, ICCE 1978; USACE Coastal Engineering Manual, part II, chapter 7 |
| Waves in the surf zone | E. B. Thornton and R. T. Guza, J. Geophys. Res. 87, 1982 |
| Waves that turn in shallow water | USACE Coastal Engineering Manual, EM 1110-2-1100, part II, chapter 3; solved with H. Zhao, A fast sweeping method for eikonal equations, Math. Comp. 74, 603-627, 2005 |
| Current driven by the wind | DNV-RP-C205, Environmental conditions and environmental loads, October 2010, 4.1.3 and 4.1.4, https://rules.dnv.com/docs/pdf/DNVPM/codes/docs/2010-10/rp-c205.pdf; the current that a wave feels after R. H. Stewart and J. W. Joy, 1974 |
| Wind behind buildings | length of the calm zone from J. E. Fackrell, 1984; wind in it from R. Roeckle, 1990; both as given in papers on QUIC-URB, https://studio.m-anage.com/ams/pdfpapers/104607.pdf and https://studio.m-anage.com/ams/pdfpapers/74015.pdf, and by J. Bernard, F. Lindberg and S. Oswald, 2023, preprint egusphere-2023-354; far wake from P. A. Taylor and J. R. Salmon, 1993; measurements of W. H. Snyder and R. E. Lawson, 1994 |
| Smooth water in the lee | C. Cox and W. Munk, 1954 |
| Water on deck | J. T. Dillingham, 1981; J. T. Dillingham and J. M. Falzarano, Three-dimensional numerical simulation of green water on deck, 3rd STAB, Gdansk, 1986; flow through openings after H. Dankowski and S. Krueger, STAB 2015, https://www.shipstab.org/files/Proceedings/STAB/STAB2015/Papers/7.2-3-Dankowski.pdf; scheme of E. Audusse et al., 2004, https://core.ac.uk/download/267950648.pdf |
| Righting arm at large angles | usual calculation of statical stability (cross curves, KN), our own code; wall-sided formula as the check |
| Roll damping, roll test and safe region of a rolling boat | form of the damping and way to read a roll test: ITTC 7.5-02-07-04.5, Estimation of Roll Damping, 2024. Ideas: J. M. Falzarano, S. W. Shaw and A. W. Troesch, 1992, doi:10.1142/S0218127492000100; J. Falzarano, I. Esparza and M. Taz Ul Mulk, J. Ship Research 39(3), 1995; J. M. Falzarano, S. Vishnubhotla and S. E. Juckett, 2010, doi:10.1115/1.4000390; J. Falzarano, A. Somayajula and R. Seah, 2015, doi:10.12989/ose.2015.5.2.055. Method of Melnikov: J. Guckenheimer and P. Holmes, 1983, doi:10.1007/978-1-4612-1140-2. Our own code, written after the ideas in these papers. J. M. Falzarano is also the academic advisor of the project |
| Tether | method: T. S. Walton and H. Polachek, Calculation of transient motion of submerged cables, Math. Comp. 14, 1960; M. Hall and A. Goupee, Validation of a lumped-mass mooring line model with DeepCwind semisubmersible model test data, Ocean Engineering 104, 2015. Tensions as constraints with compliance: M. Servin, C. Lacoursiere and N. Melin, Interactive simulation of elastic deformable materials, SIGRAD 2006; M. Macklin, M. Mueller and N. Chentanez, XPBD, Motion in Games, 2016. Our own code |
| Data of the tether | Fathom ROV Tether, page of the maker, https://bluerobotics.com/store/cables-connectors/cables/fathom-rov-tether-rov-ready/; drag and stiffness from M. von Benzon et al., 2022, doi:10.3390/jmse10121898 |
| Size of the freeing ports | International Convention on Load Lines, regulation 24, read in summaries of national laws, not in the original |
| Growth of waves | K. Hasselmann et al., 1973 (JONSWAP), and W. J. Pierson and L. Moskowitz, 1964, as given in R. H. Stewart, Introduction to Physical Oceanography, 16.4, https://geo.libretexts.org/Bookshelves/Oceanography/Introduction_to_Physical_Oceanography_(Stewart)/16%3A_Ocean_Waves/16.4%3A_Ocean-Wave_Spectra; limits for duration and depth from the Coastal Engineering Manual, EM 1110-2-1100, part II, chapter 2 |
| Wind profile and gusts | NPD (1995) and ISO 19901-1, as given in the documentation of OrcaFlex, https://www.orcina.com/webhelp/OrcaFlex/Content/html/Windspectra.htm; turbulence from M. Jeans, Wind Energy Science 9, 2024, https://wes.copernicus.org/articles/9/2001/2024/ |
| Slow push of the waves | O. M. Faltinsen et al., 1980; H. Fujii and T. Takahashi, 1975, as printed in M. Tsujimoto et al., 2008, doi:10.2534/jjasnaoe.8.177; J. N. Newman, 1974 |
| Reflection from walls | W. N. Seelig and J. P. Ahrens, 1981, coefficients as given in the Coastal Engineering Manual, EM 1110-2-1100, part II, chapter 7, https://coastalengineeringmanual.tpub.com/Part-II-Chap7/Part-II-Chap70034.htm |
| Squat | E. O. Tuck, 1966; coefficients from J. Ha and T. Gourlay, Bow and stern sinkage coefficients for cargo ships in shallow open water, PIANC, 2017 |
| Critical speed in a channel | G. Delefortrie, B. Verwilligen, K. Eloot and E. Lataire, Bank interaction effects on ships in 6 DOF, Ocean Engineering 310, 2024, doi:10.1016/j.oceaneng.2024.118614, https://www.vliz.be/imisdocs/publications/ocrd/47/407147.pdf |
| Resistance in shallow water | H. C. Raven, A new correction procedure for shallow-water effects in ship speed trials, PRADS, Copenhagen, 2016; see also Ocean Engineering 189, 2019, doi:10.1016/j.oceaneng.2019.106343 |
| Ship waves | J. H. Michell, 1898, thin-ship theory; shape in finite depth after R. Pethiyagoda, S. W. McCue and T. J. Moroney, https://arxiv.org/abs/1505.04336; edge of the wake after C. Chester, B. Friedman and F. Ursell, 1957, and F. Ursell, On Kelvin's ship-wave pattern, J. Fluid Mech. 8, 1960. The amplitude for finite depth is our own derivation, see `wake.py` |
| Height of the ship waves | D. L. Kriebel and W. N. Seelig, An empirical model for ship-generated waves, 2005, as printed in ERDC/CHL CHETN-IX-46, US Army Corps of Engineers, 2017 |
| Bow wave | F. Noblesse et al., Simple analytical relations for ship bow waves, J. Fluid Mech. 600, 2008 |
| Pull of walls and ships | potential flow with sources and images, our own derivation, see `wake.py` |
| Impact of the bow | theory of von Karman and Wagner for the entry of a wedge, our own form, see `wake.py` |
| Ship motions in waves | J. J. Jensen, A. E. Mansour and A. S. Olsen, Estimation of ship motions using closed-form expressions, Ocean Engineering 31, 2004, as in `waveresponse345.m` |
| Tide | P. Schureman, Manual of Harmonic Analysis and Prediction of Tides, U.S. Coast and Geodetic Survey SP 98, 1958; mean longitudes from J. Meeus, Astronomical Algorithms, 1998 |
| Sunlight | G. Gillette, A Daylighting Model for Building Energy Simulation, NBS Building Science Series 152, 1983, section 3.5 |
| Scattering in the water | T. J. Petzold, 1972, mean cosine 0.924 as given in the Ocean Optics Web Book, https://oceanopticsbook.info/view/scattering/level-2; shape after L. G. Henyey and J. L. Greenstein, 1941 |
| Blur by the water between the waves and the ground | small-angle model of W. H. Wells, as used in W. Hou et al., Optics Express 16, 2008 |
| Glow of the lamps | C. Kulla and M. Fajardo, Importance Sampling Techniques for Path Tracing in Participating Media, Computer Graphics Forum 31, 2012 |
| Daylight under water | Loss with the depth, equations 9 and 11b of J. T. O. Kirk (1984), Dependence of relationship between inherent and apparent optical properties of water on solar altitude, Limnology and Oceanography 29(2), 350-356 |
| Lamps of the BlueROV2 | 1500 lm, 135 degrees in water, page of the Lumen light, https://bluerobotics.com |
| Encounters of Imazu | H. Imazu, Research on collision avoidance manoeuvre, PhD thesis, University of Tokyo, 1987, with the positions in table D.1 of M. Waltz and O. Okhrin, https://arxiv.org/abs/2211.01004 |
| Thruster T200 | Blue Robotics, T200 public performance data, 10-20 V, September 2019, sheet for 16 V, in `config/t200_16v.csv` |
| Sea water | N. P. Fofonoff and R. C. Millard, Algorithms for computation of fundamental properties of seawater, UNESCO Technical Papers in Marine Science 44, 1983. Coefficients read from python-seawater, MIT license |
| Absorption of sound | M. A. Ainslie and J. G. McColm, J. Acoust. Soc. Am. 103(3), 1998 |
| Magnetic field of the earth | World Magnetic Model 2025, NOAA and British Geological Survey, file `config/WMM_2025.COF`, public domain |
| Noise of ships | A. MacGillivray and C. de Jong, A Reference Spectrum Model for Estimating Source Levels of Marine Shipping Based on Automated Identification System Data, J. Mar. Sci. Eng. 9, 369, 2021 |
| Noise of the sea | R. Coates, 1990, as given in D. E. Lucani, M. Medard and M. Stojanovic, https://arxiv.org/abs/0801.0426 |
| Echo of the seabed | K. V. Mackenzie, J. Acoust. Soc. Am. 33, 1961: law of Lambert with -27 dB |
| Data of the sonars | Cerulean Omniscan 450 SS and Blueprint Oculus M750d, data of the makers: frequency and beams only |
| Doppler current profiler | Teledyne RDI, principles of operation and coordinate transformation: formulas of four beams, side lobes above the seabed |
| Battery | O. Tremblay and L.-A. Dessaint, Experimental validation of a battery dynamic model for EV applications, World Electric Vehicle Journal 3, 2009; pack of the BlueROV2 from https://bluerobotics.com |
| Rules of the road | International Maritime Organization, Convention on the International Regulations for Preventing Collisions at Sea (COLREG), 1972 |
| Water clarity | J. R. V. Zaneveld and W. S. Pegau, Robust underwater visibility parameter, Optics Express 11, 2003: c = 4.8 / V for the visibility V of a black disk. The share of yellow substance is our own estimate |
| Coefficients from recordings | L. Ljung, System Identification: Theory for the User, 2nd ed., Prentice Hall, 1999; P. J. Huber, Robust Estimation of a Location Parameter, Annals of Mathematical Statistics 35, 1964 |
| Recordings of a BlueROV2 Heavy | V. Nan Fernandez-Ayala, https://github.com/ViktorNfa/bluerov2_dynamics, MIT license; described in https://arxiv.org/abs/2602.23053. Used for the table in `manual/fit_your_rov.md`, the files are not part of this package |
| Planner between obstacles | G. Williams, P. Drews, B. Goldfain, J. M. Rehg and E. A. Theodorou, Information Theoretic Model Predictive Control: Theory and Applications to Autonomous Driving, algorithms 1 and 2, https://arxiv.org/abs/1707.02342; smoothing filter of A. Savitzky and M. J. E. Golay, Smoothing and Differentiation of Data by Simplified Least Squares Procedures, Analytical Chemistry 36, 1627-1639, 1964 |
| Boats that avoid each other | T. A. Johansen, T. Perez and A. Cristofaro, Ship collision avoidance and COLREGS compliance using simulation-based control behavior selection with predictive hazard assessment, IEEE Trans. Intell. Transp. Syst. 17, 3407-3422, 2016, doi:10.1109/TITS.2016.2551780 (idea of the method, not their code) |

## Formulas of the ships and the ice

| Part | Source |
|---|---|
| Resistance of a ship | J. Holtrop and G. G. J. Mennen, International Shipbuilding Progress 29, 1982; J. Holtrop, International Shipbuilding Progress 31, 1984 |
| Rudders behind propellers | MMG method: H. Yasukawa and Y. Yoshimura, J. Marine Science and Technology 20, 2015; numbers of a ferry with two propellers and two rudders: M. D. A. Wicaksono, S. Hashimoto and T. Takahashi, 2021, doi:10.1016/j.ijnaoe.2020.12.006 |
| Bollard pull and thrust at speed | M. Juva and K. Riska, On the power requirement in the Finnish-Swedish ice class rules, 2002, as printed by L. Zhou et al., 2020 |
| Limits for the turning circle | International Maritime Organization, Standards for Ship Manoeuvrability, MSC.137(76), 2002 |
| Resistance in level ice | G. Lindqvist, A straightforward method for calculation of ice resistance of ships, POAC 1989, as printed by T. Fan et al., 2019, doi:10.13679/j.advps.2019.0010, J. Hu and L. Zhou, 2015, doi:10.1515/ijnaoe-2015-0044, and F. Wang et al., 2019, doi:10.21278/brod70306 |
| Turning in ice | our own model, set with the circles of two icebreakers in K. Riska, Design of ice breaking ships, https://www.eolss.net/sample-chapters/C05/E6-178-45-00.pdf |
| Resistance between floes | L. Huang et al., Marine Structures 79, 2021, doi:10.1016/j.marstruc.2021.103057; friction from L. Huang et al., 2020, doi:10.1016/j.marstruc.2020.102817; drag of a floe from T. K. Loken et al., 2022, doi:10.1063/5.0088953 |
| Old channels | K. Riska et al., 1997, as printed by M. M. Karulina et al., POAC 2019 |
| Waves between floes | M. H. Meylan, L. G. Bennetts and A. L. Kohout, 2014, doi:10.1002/2014GL060809, with the numbers in the manual of SWAN |
| Freezing point and viscosity | UNESCO Technical Papers in Marine Science 44, 1983; M. H. Sharqawy, J. H. Lienhard V and S. M. Zubair, 2010, doi:10.5004/dwt.2010.1079, with ITTC 7.5-02-01-03, 2011 |
| Growth of ice from spray | J. E. Overland, Prediction of vessel icing for near-freezing sea temperatures, Weather and Forecasting 5, 1990, as printed by J. E. Overland and T. Spindler, NOAA Technical Memorandum OAR PMEL-152, 2025, doi:10.25923/7gtg-gf90; P. Guest, Vessel Icing, Mariners Weather Log 49 (3), 2005, https://vos.noaa.gov/MWL/dec_05/ves.shtml |
| Measured cases of ice from spray | C. H. Pease and A. L. Comiskey, Vessel Icing in Alaskan Waters - 1979 to 1984 Data Set, NOAA Data Report ERL PMEL-14, 1985, https://repository.library.noaa.gov/view/noaa/9493, work of the United States Government. Table 2, typed from the scan, is in `oceantwin_core/test/data/spray_ice_cases.csv` |
| Weight and height of ice from spray | C. C. Ryerson and A. J. Gow, Ship Superstructure Icing, ERDC/CRREL TR-00-11, 2000, https://rosap.ntl.bts.gov/view/dot/14143; E. P. Lozowski, Sea Spray Icing of Ships and Offshore Structures, https://www.eolss.net/sample-chapters/c05/E6-178-62.pdf |
| Ice load of the rules | High-Speed Craft Code of the IMO, annex 5, as printed by the Maritime and Coastguard Agency in MSIS 34, annex 5, 2008 |
| Light in ice and snow | our own choice, inside the range that T. C. Grenfell and G. A. Maykut measured, J. Glaciology 18, 1977 |

## Formulas of the platforms

| Part | Source |
|---|---|
| Waves on columns | Morison's equation as in OpenFAST; R. C. MacCamy and R. A. Fuchs, Wave Forces on Piles: A Diffraction Theory, Beach Erosion Board, Technical Memorandum 69, 1954 |
| Mooring line at rest | J. M. Jonkman, doctoral thesis, NREL/TP-500-41958, 2007 |
| Mooring line that moves | M. Hall and A. Goupee, Ocean Engineering 104, 590-603, 2015, doi:10.1016/j.oceaneng.2015.05.035, the method of MoorDyn. Own code |
| Rotor | S. A. Ning, Wind Energy 17(9), 1327-1345, 2014, doi:10.1002/we.1636; M. L. Buhl, NREL/TP-500-36834, 2005, doi:10.2172/15016819. Own code |

## Formulas of the drones (experimental)

| Part | Source |
|---|---|
| Controller | T. Lee, M. Leok and N. H. McClamroch, Geometric tracking control of a quadrotor UAV on SE(3), IEEE CDC 2010, doi:10.1109/CDC.2010.5717652 |
| Ground effect | P. J. Sanchez-Cuevas, G. Heredia and A. Ollero, Int. J. Aerospace Engineering, 2017; I. C. Cheeseman and W. E. Bennett, 1955; both as printed by X. Kan et al., IEEE Robotics and Automation Letters, 2019, https://par.nsf.gov/servlets/purl/10181219 |

## Maps and climate of the real places

NOAA states that its depth models are not subject to copyright protection within the United States and are not to be used for navigation. We cut out a part of each one, see `tools/make_maps.py`, and rounded the depths to 0.1 m. Nothing else was changed.

| Used for | Source |
|---|---|
| `golden_gate.tif` | NOAA National Geophysical Data Center, San Francisco Bay, California 1/3 arc-second NAVD 88 Coastal Digital Elevation Model, 2010 |
| `monterey_canyon.tif` | the same, Monterey, California 1/3 arc-second NAVD 88 Coastal Digital Elevation Model, 2012 |
| `maui.tif` | the same, Lahaina, Hawaii 1/3 arc-second MHW Coastal Digital Elevation Model, 2007 |
| Waves, wind, water temperature | National Data Buoy Center, stations 46237, 46026, 46236, 46092 and 51213, monthly means from the ERDDAP server of NOAA CoastWatch, https://coastwatch.pfeg.noaa.gov/erddap |
| Waves and wind off Maui | regional models SWAN and WRF, Pacific Islands Ocean Observing System (PacIOOS), University of Hawaii, a part of the U.S. Integrated Ocean Observing System, https://www.pacioos.hawaii.edu |
| Tide and tidal current | harmonic constants of NOAA CO-OPS, stations 9414290, 9413450, 1615680, SFB1203 and HAI1120, https://tidesandcurrents.noaa.gov |

## Shapes

The three-dimensional models of the vehicles were drawn by us in Blender, by eye from photographs on the pages of the makers. They contain no files of the makers. The hulls of NIVALIS and ARTEMIS 56 are drawn from our own designs. BlueROV2 is a product of Blue Robotics, Otter of Maritime Robotics, and REMUS of its maker, Eelume of Eelume AS, LAUV of OceanScan-MST, and X500 of Holybro. The names belong to these companies, which have no part in this project. The dimensions of the suspension bridge follow the Bosphorus Bridge.

## Fonts

The lettering on the instruments of the viewer, OceanTwin Engraved, is our own drawing, made by `tools/font/make_font.py`, and has the MIT license of the project. The book and the guide are set in Palatino Linotype, Source Sans and Consolas. These fonts are embedded in the PDF files and are not in this repository.

## Programs that OceanTwin uses

They are not in this repository. You install them yourself, and each one keeps its own license.

| Program | License |
|---|---|
| NumPy, SciPy | BSD 3-Clause |
| PyYAML, Gymnasium, pytest | MIT |
| Pillow | MIT-CMU |
| Matplotlib | its own license, after the one of Python |
| ROS 2 Jazzy, Gazebo Harmonic | mostly Apache License 2.0 |
| ArduPilot | GNU General Public License, version 3. OceanTwin exchanges messages with it over the network and has none of its code |
| Blender | GNU General Public License. We drew the shapes with it, and the drawings are ours |

## License of the Marine Systems Simulator

Parts of `oceantwin_core` (the models of the Otter, REMUS 100 and the ships, and several functions of the table above) were written again in Python after the MATLAB files of MSS. MSS has this license:

```
MIT License

Copyright (c) 2004 Thor I. Fossen

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## License of PX4-gazebo-models

The numbers of the drone X500 come from these models. They have this license:

```
BSD 3-Clause License

Copyright (c) 2022, PX4 Autopilot for Drones
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its
   contributors may be used to endorse or promote products derived from
   this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```

## License of MoorPy

The numbers that turn the material and the thickness of a mooring line into weight, stiffness and strength come from MoorPy. It has this license:

```
BSD 3-Clause License

Copyright (c) 2021, Alliance for Sustainable Energy, LLC

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its
   contributors may be used to endorse or promote products derived from
   this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```

## License of KaTeX

The formulas of the book are set with KaTeX 0.16.21, https://katex.org. The folder `book/tools/katex` has a copy of the program, its style sheet and its fonts. The program itself does not need KaTeX. KaTeX has this license, and its fonts have the same one with the line "Copyright (c) 2018 Khan Academy":

```
The MIT License (MIT)

Copyright (c) 2013-2020 Khan Academy and other contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## Apache License

RexROV 2, `lauv_gazebo`, RotorS and the tests of OpenFAST have the Apache License 2.0, https://www.apache.org/licenses/LICENSE-2.0, with a copy in [licenses/Apache-2.0.txt](licenses/Apache-2.0.txt). Only numbers were taken from them, no files.
