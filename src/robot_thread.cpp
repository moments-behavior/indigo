#include "robot_thread.h"

float robot_speed = 1.5;
float robot_acc = 1.5;

// Define large arrays in a single translation unit to avoid multiple definition
// errors
double above_arena_j[3][6] = {
    {-1.4784, -1.4068, -1.6802, -1.6254, 1.5698, 0.0731},
    {-1.4784, -1.4068, -1.6802, -1.6254, 1.5698, 0.0731},
    {1.4221, -1.7557, 1.7293, -1.5435, -1.5725, -0.1246}};

double above_arena_tcp[3][6] = {
    {-0.1200, -0.6039, 0.4552, 0.0293, -3.1394, 0.0005},
    {-0.1200, -0.6039, 0.4552, 0.0293, -3.1394, 0.0005},
    {0.0864, -0.5978, 0.4372, 0.0389, 3.1413, -0.00007}};

double out_of_camera_low_j[3][6] = {
    {-2.8770, -1.0456, -1.4193, -2.2742, 1.5902, -1.3700},
    {-2.8770, -1.0456, -1.4193, -2.2742, 1.5902, -1.3700},
    {3.0593, -2.0234, 1.4082, -0.9546, -1.5727, 1.4282}};

double out_of_camera_low_tcp[3][6] = {
    {-0.2835, 0.0960, 0.7046, -0.1007, 3.1090, -0.0212},
    {-0.2835, 0.0960, 0.7046, -0.1007, 3.1090, -0.0212},
    {0.3317, 0.1472, 0.7007, -0.0947, 3.1401, 0.000008}};

double ball_tcp_close[3][6] = {
    {-0.7815, 0.4169, 0.8526, 0.0848, -2.8175, -1.3660},
    {-0.7815, 0.4169, 0.8526, 0.0848, -2.8175, -1.3660},
    {0.7847, 0.4186, 0.8416, -0.1657, -2.6591, -1.5822}};

double ball_tcp_far[3][6] = {
    {-0.9015, 0.4180, 0.8480, 0.4177, -2.5547, -1.6809},
    {-0.9015, 0.4180, 0.8480, 0.4177, -2.5547, -1.6809},
    {0.9093, 0.4243, 0.8368, 0.1290, 2.5648, 1.6965}};

double ball_to_dispenser_tcp[6] = {0.0, -0.0120, 0.0544, 0.0, 0.0, 0.0};

double grab_jet_board_j[3][6] = {
    {-3.1200276056872767, -1.654097696343893, -0.9367833137512207,
     -0.5435579580119629, -0.7800219694720667, -4.720938746129171},
    {-3.1200276056872767, -1.654097696343893, -0.9367833137512207,
     -0.5435579580119629, -0.7800219694720667, -4.720938746129171},
    {3.1259820461273193, -1.4752801221660157, 0.9364655653582972,
     -2.632111211816305, 0.780585765838623, 4.732767105102539}};

double remove_jet_board_j[3][6] = {
    {-2.8814271132098597, -1.572672029534811, -1.022531509399414,
     -0.540722207432129, -1.0186083952533167, -4.7188549677478235},
    {-2.8814271132098597, -1.572672029534811, -1.022531509399414,
     -0.540722207432129, -1.0186083952533167, -4.7188549677478235},
    {2.7283313274383545, -1.6064321003355921, 1.072596851979391,
     -2.6280585728087367, 1.1786084175109863, 4.728536605834961}};

double jet_board_clean_j[3][6] = {
    {-2.52519399324526, -1.749955793420309, -1.0747919082641602,
     -0.6490453046611329, -1.3942769209491175, -4.573882166539327},
    {-2.52519399324526, -1.749955793420309, -1.0747919082641602,
     -0.6490453046611329, -1.3942769209491175, -4.573882166539327},
    {2.3311028480529785, -1.9044982395567835, 2.002657715474264,
     -1.3725169462016602, 1.7492108345031738, 5.135244369506836}};

double jet_board_init_j[3][6] = {
    {-2.4988368193255823, -1.798671384850973, -1.382941722869873,
     -3.7999731502928675, -1.8123205343829554, -3.3642664591418665},
    {-2.4988368193255823, -1.798671384850973, -1.382941722869873,
     -3.7999731502928675, -1.8123205343829554, -3.3642664591418665},
    {2.104741096496582, -1.3684180539897461, 1.649609390889303,
     0.4824001032062988, 1.192514419555664, 2.8381967544555664}};

double empty_container_0_j[3][6] = {
    {-0.430937, -1.40881, -1.68048, -1.62535, 1.56987, 0.0731649},
    {-0.430937, -1.40881, -1.68048, -1.62535, 1.56987, 0.0731649},
    {0.8, -1.7557, 1.7293, -1.5435, -1.5725, -0.1246}};

double empty_container_1_tcp[3][6] = {
    {0.562837, -0.101776, 0.757065, 0.342621, 0.137841, 2.04318},
    {0.562837, -0.101776, 0.757065, 0.342621, 0.137841, 2.04318},
    {-0.6866874161394346, -0.11697694720489238, 0.6744188951215364,
     0.6775397897043435, 0.006328421684981414, -1.496652455300482}};

double bumblebee_calibration_tcp[42][6] = {
    {-0.4013659632557875, -0.48051180533217386, 0.31932112803691237,
     -1.6946430311772673, -1.683791280253057, 0.7963734737991615},
    {-0.4013998442648766, -0.4804561642737753, 0.12869910937218721,
     -1.7247272223688384, -1.706840175228155, 0.7792126131366596},
    {-0.11852520688888352, -0.7794581980446468, 0.25, -0.0036558017789607732,
     2.855440350796668, -1.2961927284131893},
    {-0.11852520688888352, -0.7794581980446468, 0.12869910937218721,
     -0.0036558017789607732, 2.855440350796668, -1.2961927284131893},
    {0.40177235520510163, -0.48949789097762764, 0.25, -1.716567502984926,
     1.7177115286916558, -0.7844327438478829},
    {0.40177235520510163, -0.48949789097762764, 0.12869910937218721,
     -1.716567502984926, 1.7177115286916558, -0.7844327438478829},
    {0.40176151665594306, -0.4895047603746021, 0.33977220207961506,
     -1.7165613062690346, 1.7177444080809092, -0.7844307118003689},
    {0.32909637632433, -0.598302913021497, 0.4814301487296304,
     -1.8762380268941437, 1.8680167790467437, -0.5965301548530111},
    {0.42887414962748105, -0.5983037362733242, 0.42296099397768516,
     1.9281435032549659, -2.1131874627070975, 1.1435115061415042},
    {0.7771591506132258, -0.6078643475339289, 0.2164364810867779,
     -1.2564383274978674, 2.147384331802701, -0.947879547516458},
    {0.9018228277589828, -0.2833004026513108, 0.21640739362798952,
     -1.668855156472308, 1.630322843752115, -0.8078818488774078},
    {0.19578158341115448, -0.2833055115826848, 0.21643444704492426,
     -1.6688616110127985, 1.630316104336373, -0.8079070463106333},
    {0.19577536602610263, -0.19733062747420554, 0.21642744781263432,
     -1.8169801613425942, 1.391282166145719, -0.6769149212465089},
    {0.19911053667239267, -0.5572409696015098, 0.41771107226271087,
     -0.7548262457890267, 2.3860703571290274, -1.1565226206670975},
    {0.19911386707332251, -0.5567695096618456, 0.2612420635450206,
     -0.33297859913136607, 2.113431972666743, -0.8611970860278089},
    {0.36389629614862523, -0.3262253961383355, 0.2612428580643037,
     -0.8901540045455758, 1.852877085182088, -0.5106825736164251},
    {0.46325598818510694, -0.5276327605214305, 0.3849329233513493,
     -0.2928046879991031, 2.8413931524367637, -1.2979958750679934},
    {0.39247222449160285, -0.7788648677349431, 0.6032861001089018,
     -0.30715670449060434, 3.006873120967279, -0.7970621766006135},
    {0.39246174361306574, -0.7788825725876901, 0.4686076861682875,
     -0.17001869360433336, 2.2111432486173, -0.7669931724913831},
    {0.3924231885034748, -0.7788729938623342, 0.27153169763957136,
     -0.16996710706779788, 2.2111480507617385, -0.7670164600077601},
    {0.11162624297032483, -0.7719186743102576, 0.2715116679838063,
     0.9237844649754245, 2.2403664764693456, -1.2335052645226958},
    {-0.40243658851932923, -0.7770717771644011, 0.2715218253020644,
     -0.6840481393197444, -2.6897163247054494, 1.4556707913227758},
    {-0.3183492220805342, -0.7404315704791811, 0.3825300662358346,
     -1.7893557242940326, -1.7843668413440368, 1.4658690806940269},
    {-0.48037299374370085, -0.9626804774670145, 0.3169197902885262,
     1.4156964373853629, 2.2847239692006673, -1.5962698843795022},
    {-0.3748292262305304, -0.3820765141939021, 0.29796521087965877,
     1.3042220742860386, 1.9405084633917327, -1.4208529568917612},
    {-0.7059785073267397, -0.4790029457542622, 0.2979773713519137,
     -1.7847384489805007, -1.6732527079556583, 0.8726968066032031},
    {-0.7399627843023369, -0.6855692226881569, 0.2612504221210583,
     -1.7568256940406475, -1.7183913245700113, 0.8967831093499307},
    {-0.876367951210921, -0.5616513441849624, 0.25697677134559843,
     1.4215532814034684, 1.5759644659504137, -1.4662563634797032},
    {-0.8768523282673728, -0.4988643302278861, 0.24485584151731238,
     1.0851759574870214, 1.717922259554797, -1.26245776191612},
    {-0.8881617035051997, -0.565266173259263, 0.35707053840547787,
     1.9127244688901162, 1.2660776142244357, -1.735315753779568},
    {-0.7059686401133413, -0.4789908589099182, 0.32918293359777084,
     -2.3228884709370954, -1.0220274161680871, 1.5269302813230134},
    {-0.6353681791848783, -0.31780703461380166, 0.32922014712209435,
     -2.2994196256218893, -1.0259414720155104, 1.5294389813120801},
    {-0.790830079420803, -0.4742085946150834, 0.32916464784305066,
     -1.345943062901357, -2.0359587017420493, 1.3492858004619896},
    {-0.7831625854758498, -0.36818726253109735, 0.20206050849675913,
     -1.6927584141973673, -1.6795789834948989, 0.9738733997956452},
    {-0.32796619673994326, -0.4552835131037311, 0.3349423415607897,
     -1.6927138191546913, -1.6796121446525598, 0.9738591250944846},
    {-0.3279404823869893, -0.45531258009980413, 0.33492093653876276,
     -1.229710132232353, -1.7411828041551882, 0.32393518585756437},
    {-0.021492253889076773, -0.5209400812419016, 0.33892079706555456,
     -1.2287862566525403, -1.7454506921747097, 0.4459243003448557},
    {-0.013442343442438914, -0.6011046173865584, 0.4170385218691465,
     -1.2116954649345353, -1.759527019118947, 0.45796925227820623},
    {-0.3500837716444889, -0.5454504527990258, 0.37481386323732724,
     -1.6693948364706948, -1.7213190198281758, 0.9549749766843305},
    {-0.35872247063023677, -0.33808973405215637, 0.3748216559866587,
     -2.1442159149110243, -0.6492289921601945, 0.44448286938873866},
    {-0.3587113229471712, -0.3380706458446674, 0.5252820145377897,
     -2.2344271854327493, -1.000003821186152, -0.07837496788570802},
    {-0.7947398198727974, -0.7888573428598097, 0.26872659443109603,
     -0.9846805933266084, -2.346061735585099, 1.1023941102779946},
};

double grimlock_calibration_tcp[34][6] = {
    {0.3978728630546222, -0.4856903443979514, 0.28, -1.7149272116216598,
     1.6968093669906001, -0.7828011080315161},
    {0.3978728630546222, -0.4856903443979514, 0.12869910937218721,
     -1.7149272116216598, 1.6968093669906001, -0.7828011080315161},
    {0.3463670242688359, -0.6262805684779698, 0.20090381771186122,
     -0.3161616100553241, 2.7502014601294458, -1.2692478946953265},
    {-0.8448066969802333, -0.4655086363988469, 0.14280793110611562,
     -0.5667813412351256, -2.6011786472212357, 1.2458608826929103},
    {-0.6895615082994692, -0.5459992016113117, 0.12659998450383814,
     -0.00829573342717564, 2.846300186964293, -1.3212956725518261},
    {-0.6852180938755619, -0.2043614022394707, 0.1266285073090068,
     -0.008372574022494502, 2.846415461978968, -1.3212705868216135},
    {-0.683505047361643, -0.20433522471115878, 0.12659983162732494,
     -1.6757867194749814, -1.7432598411769118, 0.8100223708374384},
    {-0.40282602188593186, -0.4121395700470219, 0.1266293591394895,
     -1.675742938882302, -1.7432755700979805, 0.8101180184983922},
    {-0.3390099453796124, -0.3647905944882166, 0.42671847699655324,
     -1.6757170834949493, -1.7432084432083532, 0.8100655395402989},
    {-0.33898736435243304, -0.3648266298933174, 0.36996645877760354,
     2.0866503905798663, 1.696475982810719, -1.460788881675988},
    {-0.3692446669427824, -0.2727390532487923, 0.3699709958108288,
     0.9691595528143252, 2.1822859496131293, -1.1063680585678304},
    {-0.30865936894586826, -0.07743444865419669, 0.3406514855189634,
     0.9691073839424076, 2.1822616486930873, -1.106276296854721},
    {-0.3086457604931003, -0.6855467867031725, 0.340660711719451,
     0.9490906476589639, 2.1756851994021176, -1.248491485838815},
    {-0.6678013363502945, -0.296345073071554, 0.27775086467307936,
     -0.18731503255246107, 2.155273126725202, -0.726469479635756},
    {-0.30867236828181, -0.6855371608108418, 0.34061794398312223,
     -0.4729133629229795, -2.710194640384176, 1.154932445166505},
    {-0.20771082939558289, -0.25475526166149726, 0.3406147669941948,
     -1.691755151490463, -1.7952137477154726, 0.7479722476674942},
    {-0.0914466722405181, -0.2815274146457208, 0.23169288640922095,
     -2.152458637206378, -1.5006856078023452, 1.0912505483280337},
    {-0.4336026392602338, -0.5546853479709881, 0.3145728384277122,
     -1.7705610211898635, -1.6612076585623141, 0.8681771842815803},
    {0.3434132579724059, -0.6037684729724575, 0.3146111680827385,
     -0.49734964162393963, 2.5882695829814004, -1.1880579006732477},
    {0.38091118534331925, -0.45642313192751294, 0.2709888600116927,
     0.9750754937784933, 2.2212921157884176, -1.3363166143273577},
    {0.5637633620692896, -1.0047844636814665, 0.27098862099522825,
     -0.16944421003893212, 2.184660951971349, -0.8424589640635628},
    {0.563773478556576, -0.5237536036734003, 0.27099534896441335,
     -0.4372080435582222, 2.6907260288768855, -1.1679993046970107},
    {0.9462166856833765, -0.50979247621845, 0.27096424102892835,
     -0.6311033925926033, 2.603828851443081, -1.1247716923700286},
    {0.9505245636843063, -0.6419446331063949, 0.27096372638909166,
     -1.6184078917203353, 1.8999379947832853, -0.8541538894164593},
    {0.9505147923729346, -0.6419673646658164, 0.2709486051471176,
     -2.005558776158122, 1.628530679186926, -1.765598815717714},
    {0.48659674893453553, -0.37392143279283163, 0.27099015110920033,
     -2.2843547904380435, 1.2446667170650147, -1.613115921620901},
    {0.5112181403173162, -0.3379317722765891, 0.459580853812573,
     -2.185647925063355, 1.218762983662721, -1.608616816625094},
    {0.3135376486200251, -0.07686602259933113, 0.4366752355809916,
     2.4112459009872453, -0.7195750899112969, 0.3466011426773949},
    {0.27988036515536713, -0.25121641761716024, 0.45959974223034705,
     2.644627673827657, -1.1082809096769575, 0.5758359244978316},
    {0.3160243494564694, -0.4894328544040917, 0.33845310835689235,
     -1.8388317658681006, 1.8334462625174153, -1.4089842782278945},
    {0.8680887584345299, -0.32546746550911904, 0.33844269814321964,
     -1.4970228896273643, 1.9467482161677725, -0.8679965149683926},
    {0.8681317944648483, -0.6715805610331999, 0.33847548177203624,
     -1.5805002266985426, 1.8537052029217287, -0.8241322668990398},
    {0.8681069378170515, -0.6716118319728626, 0.3384210453250869,
     -1.1702267769970782, 1.85154851684385, -0.23246567912806756},
    {0.5119863327933759, -0.6597282149794751, 0.26127034846608876,
     -1.552975554655566, 1.8146110561050888, -0.8466028961572474}};

// 63mm height, 163mm, add 100mm
// double ball_calibration[9][6] = {{-0.6, -0.6, 0.08, 0.16790360611837316,
//                                   -2.792832972913285, 1.3026035655937596},
//                                  {0.0, -0.6, 0.08, 0.16786687592431898,
//                                   -2.792868371528718, 1.3025729999419224},
//                                  {0.6, -0.6, 0.08, 0.16794451362037963,
//                                   -2.7928770459868777, 1.3025499588603158},
//                                  {0.6, -1.2, 0.08, 0.16796607379807998,
//                                   -2.7928418894482503, 1.3025749414918588},
//                                  {-0.0, -1.2, 0.08, 0.16790585197775845,
//                                   -2.7928564013528785, 1.3025340346599896},
//                                  {-0.6, -1.2, 0.08, 0.16793592528798582,
//                                   -2.7928284410921655, 1.3026140247825928},
//                                  {-0.6, -1.2, 0.18, 0.1678918951054472,
//                                   -2.7928810892898674, 1.3025426951530414},
//                                  {-0.6, -1.2, 0.28, 0.16789499580193715,
//                                   -2.792813927060735, 1.3025869135184251},
//                                  {-0.6, -1.2, 0.38, 0.16789499580193715,
//                                   -2.792813927060735, 1.3025869135184251}};

// more points per robot
double ball_calibration[56][6] = {
    {-0.7, -0.55, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.7, -0.55, 0.18, 0.167904, -2.79283, 1.3026},
    {-0.5, -0.55, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.5, -0.55, 0.18, 0.167904, -2.79283, 1.3026},
    {-0.2, -0.55, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.2, -0.55, 0.18, 0.167904, -2.79283, 1.3026},
    {0.2, -0.55, 0.08, 0.167904, -2.79283, 1.3026},
    {0.2, -0.55, 0.18, 0.167904, -2.79283, 1.3026},
    {0.5, -0.55, 0.08, 0.167904, -2.79283, 1.3026},
    {0.5, -0.55, 0.18, 0.167904, -2.79283, 1.3026},
    {0.7, -0.55, 0.08, 0.167904, -2.79283, 1.3026},
    {0.7, -0.55, 0.18, 0.167904, -2.79283, 1.3026},
    {-0.7, -0.7, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.7, -0.7, 0.18, 0.167904, -2.79283, 1.3026},
    {-0.5, -0.7, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.5, -0.7, 0.18, 0.167904, -2.79283, 1.3026},
    {-0.2, -0.7, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.2, -0.7, 0.18, 0.167904, -2.79283, 1.3026},
    {0.2, -0.7, 0.08, 0.167904, -2.79283, 1.3026},
    {0.2, -0.7, 0.18, 0.167904, -2.79283, 1.3026},
    {0.5, -0.7, 0.08, 0.167904, -2.79283, 1.3026},
    {0.5, -0.7, 0.18, 0.167904, -2.79283, 1.3026},
    {0.7, -0.7, 0.08, 0.167904, -2.79283, 1.3026},
    {0.7, -0.7, 0.18, 0.167904, -2.79283, 1.3026},
    {-0.7, -0.9, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.7, -0.9, 0.18, 0.167904, -2.79283, 1.3026},
    {-0.5, -0.9, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.5, -0.9, 0.18, 0.167904, -2.79283, 1.3026},
    {-0.2, -0.9, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.2, -0.9, 0.18, 0.167904, -2.79283, 1.3026},
    {0.2, -0.9, 0.08, 0.167904, -2.79283, 1.3026},
    {0.2, -0.9, 0.18, 0.167904, -2.79283, 1.3026},
    {0.5, -0.9, 0.08, 0.167904, -2.79283, 1.3026},
    {0.5, -0.9, 0.18, 0.167904, -2.79283, 1.3026},
    {0.7, -0.9, 0.08, 0.167904, -2.79283, 1.3026},
    {0.7, -0.9, 0.18, 0.167904, -2.79283, 1.3026},
    {-0.7, -1.2, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.7, -1.2, 0.18, 0.167904, -2.79283, 1.3026},
    {-0.5, -1.2, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.5, -1.2, 0.18, 0.167904, -2.79283, 1.3026},
    {-0.2, -1.2, 0.08, 0.167904, -2.79283, 1.3026},
    {-0.2, -1.2, 0.18, 0.167904, -2.79283, 1.3026},
    {0.2, -1.2, 0.08, 0.167904, -2.79283, 1.3026},
    {0.2, -1.2, 0.18, 0.167904, -2.79283, 1.3026},
    {0.5, -1.2, 0.08, 0.167904, -2.79283, 1.3026},
    {0.5, -1.2, 0.18, 0.167904, -2.79283, 1.3026},
    {0.7, -1.2, 0.08, 0.167904, -2.79283, 1.3026},
    {0.7, -1.2, 0.18, 0.167904, -2.79283, 1.3026},
    {0.301352, -1.07313, 0.134367, 0.167904, -2.79283, 1.3026},
    {-0.0672337, -0.879768, 0.0951054, 0.167904, -2.79283, 1.3026},
    {0.394458, -0.927521, 0.15621, 0.167904, -2.79283, 1.3026},
    {0.217105, -0.593941, 0.140533, 0.167904, -2.79283, 1.3026},
    {-0.446405, -0.763681, 0.150647, 0.167904, -2.79283, 1.3026},
    {0.523185, -0.656343, 0.118362, 0.167904, -2.79283, 1.3026},
    {0.287254, -0.883951, 0.167656, 0.167904, -2.79283, 1.3026},
    {0.314671, -1.01366, 0.16145, 0.167904, -2.79283, 1.3026}};

// double ball_calibration[9][6] = {{-0.6, -0.8, 0.3, -0.42033047647708693,
//                                   2.0228969106333503, -1.969016527825429},
//                                  {0.0, -0.8, 0.3, -0.42033047647708693,
//                                   2.0228969106333503, -1.969016527825429},
//                                  {0.6, -0.8, 0.3, -0.42033047647708693,
//                                   2.0228969106333503, -1.969016527825429},
//                                  {0.6, -1.2, 0.3, -0.42033047647708693,
//                                   2.0228969106333503, -1.969016527825429},
//                                  {-0.0, -1.2, 0.3, -0.42033047647708693,
//                                   2.0228969106333503, -1.969016527825429},
//                                  {-0.6, -1.2, 0.3, -0.42033047647708693,
//                                   2.0228969106333503, -1.969016527825429},
//                                  {-0.6, -1.2, 0.4, -0.42033047647708693,
//                                   2.0228969106333503, -1.969016527825429},
//                                  {-0.6, -1.2, 0.5, -0.42033047647708693,
//                                   2.0228969106333503, -1.969016527825429},
//                                  {-0.6, -1.2, 0.6, -0.42033047647708693,
//                                   2.0228969106333503, -1.969016527825429}};

void robot_power_on(RobotRig *robot_rig, int robot_idx) {
    RobotData *robot = &robot_rig->robots[robot_idx];

    std::string work_ip;
    if (robot->control_state.offline_mode) {
        work_ip = robot->offline_ip;
    } else {
        work_ip = robot->ip;
    }
    RTDEReceiveInterface robot_receive(work_ip);
    std::cout << decode_robot_status(robot_receive.getRobotStatus())
              << std::endl;

    RobotStatus robot_status =
        decode_robot_status(robot_receive.getRobotStatus());
    DashboardClient dash(work_ip);
    if (robot_status.power_on) {
        std::cout << "Robot already powered on." << std::endl;
    } else {
        dash.connect();
        dash.powerOn();
        for (int i = 0; i < 50; ++i) { // ~5s timeout
            std::this_thread::sleep_for(100ms);
            if (dash.robotmode() == "IDLE")
                break;
        }
        dash.brakeRelease();           // releases brakes
        for (int i = 0; i < 50; ++i) { // ~5s timeout
            std::this_thread::sleep_for(100ms);
            if (dash.robotmode() == "IDLE")
                break;
        }
    }
}

void robot_power_off(RobotRig *robot_rig, int robot_idx) {
    RobotData *robot = &robot_rig->robots[robot_idx];

    std::string work_ip;
    if (robot->control_state.offline_mode) {
        work_ip = robot->offline_ip;
    } else {
        work_ip = robot->ip;
    }
    RTDEReceiveInterface robot_receive(work_ip);
    std::cout << decode_robot_status(robot_receive.getRobotStatus())
              << std::endl;

    RobotStatus robot_status =
        decode_robot_status(robot_receive.getRobotStatus());
    DashboardClient dash(work_ip);
    if (robot_status.power_on) {
        dash.connect();
        dash.powerOff();
    }
}

static bool is_motion_cmd(Cmd c) {
    return (c == Cmd::UP || c == Cmd::DOWN || c == Cmd::LEFT ||
            c == Cmd::RIGHT || c == Cmd::FORWARD || c == Cmd::BACKWARD);
}

static std::vector<double> make_motion_vector(Cmd c, double s) {
    switch (c) {
    case Cmd::UP:
        return {0.0, 0.0, -s, 0.0, 0.0, 0.0};
    case Cmd::DOWN:
        return {0.0, 0.0, s, 0.0, 0.0, 0.0};
    case Cmd::LEFT:
        return {-s, 0.0, 0.0, 0.0, 0.0, 0.0};
    case Cmd::RIGHT:
        return {s, 0.0, 0.0, 0.0, 0.0, 0.0};
    case Cmd::FORWARD:
        return {0.0, -s, 0.0, 0.0, 0.0, 0.0};
    case Cmd::BACKWARD:
        return {0.0, s, 0.0, 0.0, 0.0, 0.0};
    default:
        return std::vector<double>(6, 0.0);
    }
}

static inline vec3 rot_error_base(vec3 r_cur, vec3 r_tgt) {
    quat q_cur = quat_from_rotvec(r_cur);
    quat q_tgt = quat_from_rotvec(r_tgt);

    // Make sure we take the shortest quaternion representation
    // (q and -q are the same rotation, but the "shortest error" matters)
    if (dot(q_cur, q_tgt) < 0.0f) {
        q_tgt.x = -q_tgt.x;
        q_tgt.y = -q_tgt.y;
        q_tgt.z = -q_tgt.z;
        q_tgt.w = -q_tgt.w;
    }

    quat q_err = q_tgt * inv(q_cur); // <-- NOTE THE ORDER
    return rotvec_from_quat(q_err); // rotation-vector error in BASE frame (rad)
}

void robot_jog(RobotRig *robot_rig, int robot_idx, double *joint_position,
               double *gripper_velocity) {
    RobotData *robot = &robot_rig->robots[robot_idx];

    std::string work_ip =
        robot->control_state.offline_mode ? robot->offline_ip : robot->ip;

    RTDEReceiveInterface robot_receive(work_ip);
    DashboardClient dash(work_ip);
    dash.connect();

    if (robot_receive.isProtectiveStopped()) {
        std::cout << "Clearing protective stop…: " << robot_idx << std::endl;
        dash.closeSafetyPopup();
        dash.closePopup();
        dash.unlockProtectiveStop();
    }

    RTDEControlInterface robot_control(work_ip);
    RobotGripper gripper(work_ip, 63352, true, &joint_position[6],
                         gripper_velocity, robot->control_state.offline_mode,
                         false);

    std::thread virtual_robot_thread(&sync_virtual_robot_thread, &robot_receive,
                                     &gripper, joint_position, robot);

    // --- Jog state (your existing) ---
    std::vector<double> speed_vector(6, 0.0);
    robot_control.jogStart(speed_vector, RTDEControlInterface::FEATURE_TOOL);
    Cmd last_motion_cmd = Cmd::IDLE;

    // --- Servo params (gentle defaults) ---
    const double CONTROL_DT = 1.0 / 125.0; // 125 Hz
    const double V_MIN_L = 0.05;           // m/s (cartesian min)
    const double V_MAX_L = 0.5;            // m/s (cartesian max)
    const double A_LINEAR = 1.0;           // m/s^2 for speedL
    const double P_GAIN_L =
        1.0; // speed = clamp(P_GAIN_L*dist, V_MIN_L, V_MAX_L)

    const double A_JOINT = 1.0; // rad/s^2 for speedJ
    const double V_MAX_J = 0.5; // rad/s cap per joint (tune)
    const double KQ = 1.0; // proportional gain for joint error -> joint vel

    // Optional stop thresholds
    const double POS_TOL = 0.5e-3;         // 0.5 mm
    const double Q_TOL = 0.5 * M_PI / 180; // 0.5 deg in rad

    // Gains/limits
    constexpr double K_ROT = 2.0;    // (rad/s)/rad
    constexpr double W_MAX = 1.0;    // rad/s
    constexpr double ROT_TOL = 0.01; // rad (~0.6 deg)

    // Mode tracking to do clean hand-offs
    UIMode last_mode = UIMode::Jog;

    while (robot->control_state.activate) {
        auto t_start = robot_control.initPeriod();

        auto curr = robot_receive.getActualTCPPose(); // size 6
        for (int i = 0; i < 6; ++i) {
            g_actual_tcp[robot_idx][i].store(curr[i],
                                             std::memory_order_release);
        }

        // --------- One-shot IK request handler (runs in robot_jog thread)
        // ----------
        if (g_ik_request[robot_idx].exchange(false,
                                             std::memory_order_acq_rel)) {
            try {
                // Read the current target TCP for this robot
                const auto &tcp =
                    g_servo_target[robot_idx]; // [x,y,z,rx,ry,rz] base frame

                // Use current joints as seed to bias a nearby IK solution
                auto qnear =
                    robot_receive.getActualQ(); // std::vector<double> size 6

                // Some ur_rtde versions expose different overloads; try with
                // qnear first
                std::vector<double> q_sol = robot_control.getInverseKinematics(
                    std::vector<double>(tcp.begin(), tcp.end()));

                if (q_sol.size() == 6) {
                    for (int i = 0; i < 6; ++i)
                        g_servo_target_q[robot_idx][i] = q_sol[i];
                    g_ik_status[robot_idx].store(IKStatus::Ok,
                                                 std::memory_order_release);
                } else {
                    g_ik_status[robot_idx].store(IKStatus::Fail,
                                                 std::memory_order_release);
                }
            } catch (...) {
                g_ik_status[robot_idx].store(IKStatus::Fail,
                                             std::memory_order_release);
            }
        }
        // ---------------------------------------------------------------------------

        // --- Decide UI mode for this robot ---
        UIMode mode = g_ui_mode[robot_idx].load(std::memory_order_acquire);

        // --- Handle transitions between Jog <-> Servo ---
        if (mode != last_mode) {
            if (last_mode == UIMode::Jog) {
                robot_control.jogStop(); // leaving Jog
            } else {
                robot_control.speedStop(); // leaving Servo
            }
            last_motion_cmd = Cmd::IDLE;
            std::fill(speed_vector.begin(), speed_vector.end(), 0.0);

            if (mode == UIMode::Jog) {
                // restart jogging with zero speed so it's ready
                robot_control.jogStart(speed_vector,
                                       RTDEControlInterface::FEATURE_TOOL);
            }
            last_mode = mode;
        }

        if (mode == UIMode::Jog) {
            // ----------------- JOG MODE (your code) -----------------
            if (g_selected_robot.load(std::memory_order_acquire) == robot_idx) {
                Cmd cmd = g_cmd.load(std::memory_order_acquire);
                double speed_magnitude =
                    g_speed_mag.load(std::memory_order_acquire);

                if (is_motion_cmd(cmd)) {
                    if (cmd != last_motion_cmd) {
                        speed_vector = make_motion_vector(cmd, speed_magnitude);
                        robot_control.jogStart(
                            speed_vector, RTDEControlInterface::FEATURE_TOOL);
                        last_motion_cmd = cmd;
                    }
                } else {
                    // Stop motion if active
                    if (last_motion_cmd != Cmd::IDLE) {
                        speed_vector.assign(6, 0.0);
                        robot_control.jogStart(
                            speed_vector, RTDEControlInterface::FEATURE_TOOL);
                        last_motion_cmd = Cmd::IDLE;
                    }

                    // Edge-triggered gripper actions
                    switch (cmd) {
                    case Cmd::GRIPPER_ACTIVATE:
                        gripper.active();
                        g_cmd.store(Cmd::IDLE, std::memory_order_release);
                        break;
                    case Cmd::GRIPPER_OPEN:
                        gripper.open_async(&robot->control_state);
                        g_cmd.store(Cmd::IDLE, std::memory_order_release);
                        break;
                    case Cmd::GRIPPER_CLOSE:
                        gripper.close_async(&robot->control_state);
                        g_cmd.store(Cmd::IDLE, std::memory_order_release);
                        break;
                    default:
                        break; // IDLE or unknown
                    }
                }
            }
            // --------------------------------------------------------

        } else { // ----------------- UIMode::Servo --------------------
            // ImGui "hold" drives this flag
            bool held = g_servo_hold[robot_idx].load(std::memory_order_acquire);

            if (!held) {
                robot_control.speedStop(); // immediate gentle halt
            } else {
                // Which servo kind? 0 = SpeedL, 1 = SpeedJ
                int kind_idx =
                    g_servo_kind_idx[robot_idx].load(std::memory_order_acquire);

                if (kind_idx == 0) {
                    // -------- SpeedL: Cartesian velocity toward target pose
                    // --------
                    const auto &tgt = g_servo_target[robot_idx];

                    double dx = tgt[0] - curr[0];
                    double dy = tgt[1] - curr[1];
                    double dz = tgt[2] - curr[2];
                    double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

                    vec3 r_cur{(f32)curr[3], (f32)curr[4], (f32)curr[5]};
                    vec3 r_tgt{(f32)tgt[3], (f32)tgt[4], (f32)tgt[5]};

                    // vec3 r_err = rot_error_for_speedL(r_cur, r_tgt);
                    // vec3 r_err = rot_error_rotvec(r_cur, r_tgt);
                    vec3 r_err = rot_error_base(r_cur, r_tgt);
                    double ang_err = l2_norm(r_err);

                    // Stop if close enough
                    if (dist <= POS_TOL && ang_err <= ROT_TOL) {
                        robot_control.speedStop();
                    } else {
                        std::array<double, 6> v{0, 0, 0, 0, 0, 0};
                        double vmag =
                            std::clamp(P_GAIN_L * dist, V_MIN_L, V_MAX_L);
                        v[0] = vmag * dx / dist;
                        v[1] = vmag * dy / dist;
                        v[2] = vmag * dz / dist;

                        // Angular velocity command
                        vec3 w = (f32)K_ROT * r_err; // rad/s
                        double wnorm = l2_norm(w);
                        if (wnorm > W_MAX)
                            w = (f32)(W_MAX / wnorm) * w;

                        v[3] = w.x;
                        v[4] = w.y;
                        v[5] = w.z;

                        robot_control.speedL(
                            std::vector<double>{v.begin(), v.end()}, A_LINEAR,
                            CONTROL_DT);
                    }

                } else {
                    // -------- SpeedJ: Joint velocity toward joint target
                    // --------
                    const auto &q_tgt = g_servo_target_q[robot_idx];
                    auto q_cur = robot_receive.getActualQ();

                    // Compute max joint error to allow stop near target
                    double max_abs_err = 0.0;
                    std::array<double, 6> dq{};
                    for (int i = 0; i < 6; ++i) {
                        double e = q_tgt[i] - q_cur[i]; // rad
                        max_abs_err = std::max(max_abs_err, std::abs(e));
                        double v = KQ * e; // rad/s
                        // clamp velocity
                        if (v > V_MAX_J)
                            v = V_MAX_J;
                        if (v < -V_MAX_J)
                            v = -V_MAX_J;
                        dq[i] = v;
                    }

                    if (max_abs_err <= Q_TOL) {
                        robot_control.speedStop();
                    } else {
                        robot_control.speedJ(
                            std::vector<double>{dq.begin(), dq.end()}, A_JOINT,
                            CONTROL_DT);
                    }
                }
            }
        }

        robot_control.waitPeriod(t_start);
    }

    // Shutdown
    robot_control.jogStop();
    robot_control.speedStop();
    robot_control.stopScript();

    if (virtual_robot_thread.joinable())
        virtual_robot_thread.join();
}

void robot_work(RobotRig *robot_rig, int robot_idx, double *joint_position,
                double *gripper_velocity) {
    RobotData *robot = &robot_rig->robots[robot_idx];

    std::string work_ip;
    if (robot->control_state.offline_mode) {
        work_ip = robot->offline_ip;
    } else {
        work_ip = robot->ip;
    }
    RTDEReceiveInterface robot_receive(work_ip);
    RTDEControlInterface robot_control(work_ip);
    RobotGripper gripper(work_ip, 63352, true, &joint_position[6],
                         gripper_velocity, robot->control_state.offline_mode,
                         true);

    std::thread virtual_robot_thread =
        std::thread(&sync_virtual_robot_thread, &robot_receive, &gripper,
                    joint_position, robot);

    fprintf(stderr, "[robot_work] idx=%d ip=%s tid=%ld starting\n", robot_idx,
            work_ip.c_str(), (long)syscall(SYS_gettid));

    while (robot->control_state.activate) {
        bool did_work = false;
        // std::this_thread::sleep_for(std::chrono::milliseconds(200));
        while (!robot->queue->empty()) {
            did_work = true;
            {
                const std::lock_guard<std::mutex> lock(
                    g_robot_mutex[robot_idx]);
                g_robot_state[robot_idx] = RobotBusy;
            }
            ThreadMessage message = robot->queue->pop();
            // t_start = robot_control.initPeriod();

            switch (message.action) {
            case StartTeachMode: {
                if (robot_control.teachMode()) {
                    robot->control_state.mode = TeachMode;
                }
                break;
            }
            case EndTeachMode: {
                if (robot_control.endTeachMode()) {
                    robot->control_state.mode = RemoteMode;
                }
                break;
            }
            case OpenGripper: {
                gripper.move(140);
                break;
            }
            case CloseGripper: {
                gripper.close();
                break;
            }
            case StopJ: {
                robot_control.stopJ(1.0);
                break;
            }
            case GoAboveArena:
                go_above_arena(&robot_control, &robot_receive,
                               &robot->control_state, above_arena_j[robot_idx],
                               robot_speed, robot_acc);
                break;
            case GoHome: {
                go_home(&robot_control, &robot_receive, &robot->control_state,
                        out_of_camera_low_j[robot_idx], 0.5, 0.5);
                break;
            }
            case EmptyContainer: {
                pick_up_object(&robot_control, &gripper, &robot->control_state,
                               above_arena_j[robot_idx],
                               message.object->current_robot_tcp, robot_speed,
                               robot_acc, message.object->gripper_grab_width);
                empty_container(&robot_control, &gripper, &robot->control_state,
                                message.object->current_robot_tcp,
                                above_arena_j[robot_idx],
                                empty_container_0_j[robot_idx],
                                empty_container_1_tcp[robot_idx], robot_speed,
                                robot_acc, message.object->gripper_grab_width);
                break;
            }
            case GrabBall: {
                if (robot_rig->dispenser_close[robot_idx]) {
                    grab_ball(&robot_control, &gripper, &robot->control_state,
                              out_of_camera_low_j[robot_idx],
                              ball_to_dispenser_tcp, ball_tcp_close[robot_idx],
                              above_arena_j[robot_idx], 1.0, 1.0,
                              message.object->gripper_grab_width);
                } else {
                    grab_ball(&robot_control, &gripper, &robot->control_state,
                              out_of_camera_low_j[robot_idx],
                              ball_to_dispenser_tcp, ball_tcp_far[robot_idx],
                              above_arena_j[robot_idx], 1.0, 1.0,
                              message.object->gripper_grab_width);
                }
                if (robot_rig->decrese_ball_counter[robot_idx] == 1) {
                    robot_rig->dispenser_close[robot_idx] =
                        !robot_rig->dispenser_close[robot_idx];
                    robot_rig->decrese_ball_counter[robot_idx] =
                        robot_rig->max_number_of_dispense_balls;
                } else {
                    robot_rig->decrese_ball_counter[robot_idx]--;
                }
                break;
            }
            case GrabBallCalib: {
                grab_ball(&robot_control, &gripper, &robot->control_state,
                          out_of_camera_low_j[robot_idx], ball_to_dispenser_tcp,
                          ball_tcp_close[robot_idx], above_arena_j[robot_idx],
                          1.0, 1.0, message.object->gripper_grab_width);
                ball_movement(&robot_control, &gripper, &robot->control_state,
                              ball_calibration, 56, 0.5, 0.5);
                go_home(&robot_control, &robot_receive, &robot->control_state,
                        out_of_camera_low_j[robot_idx], 0.5, 0.5);
                calib_state = CalibIdle;
                break;
            }
            case CameraCalibration: {
                grab_jet_board(
                    &robot_control, &gripper, &robot->control_state,
                    out_of_camera_low_j[robot_idx], grab_jet_board_j[robot_idx],
                    remove_jet_board_j[robot_idx], jet_board_clean_j[robot_idx],
                    jet_board_init_j[robot_idx], 0.8, 0.8);
                if (robot_idx == 0) {
                    board_movement(&robot_control, &gripper,
                                   &robot->control_state,
                                   bumblebee_calibration_tcp, 42, 0.4, 0.4);
                } else if (robot_idx == 2) {
                    board_movement(&robot_control, &gripper,
                                   &robot->control_state,
                                   grimlock_calibration_tcp, 34, 0.4, 0.4);
                }
                put_jet_board_back(
                    &robot_control, &gripper, &robot->control_state,
                    out_of_camera_low_j[robot_idx], grab_jet_board_j[robot_idx],
                    remove_jet_board_j[robot_idx], jet_board_clean_j[robot_idx],
                    jet_board_init_j[robot_idx], 0.8, 0.8);
                break;
            }
            case GiveBall: {
                give_ball(&robot_control, &gripper, &robot->control_state,
                          &message.object->robot_tcp,
                          message.object->current_robot_tcp,
                          above_arena_tcp[robot_idx], robot_speed, robot_acc);
                break;
            }
            case DropBall: {
                drop_ball(
                    &robot_control, &gripper, &robot->control_state,
                    message.object->current_robot_tcp, above_arena_j[robot_idx],
                    out_of_camera_low_j[robot_idx], robot_speed, robot_acc);
                break;
            }
            case DropBallNoRetreat: {
                drop_ball_no_retreat(&robot_control, &gripper,
                                     &robot->control_state,
                                     message.object->current_robot_tcp,
                                     robot_speed, robot_acc);
                break;
            }
            case GrabObjectFloor: {
                grab_object_floor(
                    &robot_control, &gripper, &robot->control_state,
                    out_of_camera_low_j[robot_idx],
                    message.object->initial_robot_tcp, above_arena_j[robot_idx],
                    robot_speed, robot_acc, message.object->gripper_grab_width);
                break;
            }
            case PutObjectFloor: {
                pick_up_object(&robot_control, &gripper, &robot->control_state,
                               above_arena_j[robot_idx],
                               message.object->current_robot_tcp, robot_speed,
                               robot_acc, message.object->gripper_grab_width);
                put_object_floor(
                    &robot_control, &gripper, &robot->control_state,
                    out_of_camera_low_j[robot_idx],
                    message.object->initial_robot_tcp, above_arena_j[robot_idx],
                    robot_speed, robot_acc, message.object->gripper_grab_width);
                message.object->t_state.state = OFFARENA;
                break;
            }
            case PlaceObjectAt: {
                place_object_at(&robot_control, &gripper, &robot->control_state,
                                &message.object->robot_tcp,
                                message.object->current_robot_tcp,
                                out_of_camera_low_j[robot_idx],
                                above_arena_j[robot_idx],
                                above_arena_tcp[robot_idx], robot_speed,
                                robot_acc, message.object->gripper_grab_width);
                message.object->t_state.state = ONARENA;
                break;
            }
            case PlaceObjectAtThenHome: {
                place_object_at_then_home(
                    &robot_control, &gripper, &robot->control_state,
                    &message.object->robot_tcp,
                    message.object->current_robot_tcp,
                    out_of_camera_low_j[robot_idx], above_arena_j[robot_idx],
                    above_arena_tcp[robot_idx], robot_speed, robot_acc,
                    message.object->gripper_grab_width);
                message.object->t_state.state = ONARENA;
                break;
            }
            case PlaceBallOn: {
                place_ball_on(&robot_control, &gripper, &robot->control_state,
                              &message.object->robot_tcp,
                              message.object->current_robot_tcp,
                              above_arena_tcp[robot_idx], robot_speed,
                              robot_acc);
                break;
            }
            case ReplaceObject: {
                replace_object(&robot_control, &gripper, &robot->control_state,
                               &message.object->robot_tcp,
                               message.object->current_robot_tcp,
                               out_of_camera_low_j[robot_idx],
                               above_arena_j[robot_idx],
                               above_arena_tcp[robot_idx], 1.0, 1.0,
                               message.object->gripper_grab_width);
                message.object->t_state.state = ONARENA;
                break;
            }
            case ReplaceObjectThenHome: {
                replace_object_then_home(
                    &robot_control, &gripper, &robot->control_state,
                    &message.object->robot_tcp,
                    message.object->current_robot_tcp,
                    out_of_camera_low_j[robot_idx], above_arena_j[robot_idx],
                    above_arena_tcp[robot_idx], 1.0, 1.0,
                    message.object->gripper_grab_width);
                message.object->t_state.state = ONARENA;
                break;
            }
            case ReplaceObjectFromDrop: {
                replace_object_from_drop(
                    &robot_control, &gripper, &robot->control_state,
                    &message.object->robot_tcp,
                    message.object->current_robot_tcp,
                    out_of_camera_low_j[robot_idx], above_arena_j[robot_idx],
                    robot_speed, robot_acc,
                    message.object->gripper_grab_width);
                message.object->t_state.state = ONARENA;
                break;
            }
            case ReplaceObjectFromDropSwap: {
                // Rebuild current_robot_tcp so the pickup approaches the
                // container from the perpendicular side with the gripper
                // yaw rotated 90°. The placement target (robot_tcp) was
                // already set in the state machine via
                // set_next_container_tcp_swap.
                RobotTCP swap_pickup;
                set_robot_container_tcp_swap(
                    message.object->t_state.xyz,
                    message.object->t_state.rz, robot, &swap_pickup,
                    robot_idx);
                double zero_orien[6] = {0, 0, 0,
                                        0, -3.1415415898433214, 0};
                tcp_from(&robot_control,
                         message.object->current_robot_tcp, zero_orien,
                         &swap_pickup.pos, &swap_pickup.rz);

                replace_object_from_drop(
                    &robot_control, &gripper, &robot->control_state,
                    &message.object->robot_tcp,
                    message.object->current_robot_tcp,
                    out_of_camera_low_j[robot_idx], above_arena_j[robot_idx],
                    robot_speed, robot_acc,
                    message.object->gripper_grab_width);
                message.object->t_state.state = ONARENA;
                break;
            }
            case UpdateObjectTcp: {
                tcp_from(&robot_control, message.object->current_robot_tcp,
                         above_arena_tcp[robot_idx],
                         &message.object->robot_tcp.pos,
                         &message.object->robot_tcp.rz);
                break;
            }
            case GetPose: {
                get_pose(&robot_receive, robot->rotation_matrix, robot->tvec);
                break;
            }
            }
        }

        {
            const std::lock_guard<std::mutex> lock(g_robot_mutex[robot_idx]);
            g_robot_state[robot_idx] = RobotIdle;
        }

        if (!did_work) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    robot_control.stopScript();
    virtual_robot_thread.join();
    printf("Robot thread exit\n");
}
