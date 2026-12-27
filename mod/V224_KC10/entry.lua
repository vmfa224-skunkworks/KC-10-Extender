-- V224 KC-10A Extender 1.0.0: AI tanker, two aircraft: V224_KC10A (centerline hose), V224_KC10A_BOOM (centerline boom). VMFA-224 Skunkworks, coffeeware: see LICENSE.txt
-- The server and all clients must run the same version. Source: https://github.com/vmfa224-skunkworks/KC-10-Extender
-- THIS MATERIAL IS NOT MADE OR SUPPORTED BY EAGLE DYNAMICS SA.
declare_plugin("V224 KC-10A Extender", {
	installed = true, dirName = current_mod_path, displayName = _("V224 KC-10A Extender (224)"),
	version = "1.0.0", state = "installed", developerName = "VMFA-224",
	info = _("AI tanker: McDonnell Douglas KC-10A Extender in two types, with a centerline hose or with a centerline boom. THIS MATERIAL IS NOT MADE OR SUPPORTED BY EAGLE DYNAMICS SA."),
})
mount_vfs_model_path(current_mod_path .. "/Shapes")
mount_vfs_texture_path(current_mod_path .. "/Textures")
mount_vfs_liveries_path(current_mod_path .. "/Liveries")

-- Tail logo lights: two lamps on the horizontal stabilizer shine on the fin at night. The same lamps are in light groups 2 and 5 to 12, appended to the lights of each aircraft
local TAIL_LIGHTS = {
	V224_KC10A = {
		[2] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[5] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[6] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[7] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[8] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[9] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[10] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[11] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[12] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
	},
	V224_KC10A_BOOM = {
		[2] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[5] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[6] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[7] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[8] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[9] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[10] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[11] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
		[12] = {
			{ typename = "Spot", position = {-20.90, 2.16, -6.50}, direction = {azimuth = math.rad(92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
			{ typename = "Spot", position = {-20.90, 2.16, 6.50}, direction = {azimuth = math.rad(-92.7), elevation = math.rad(-46.0)}, color = {1, 0.72, 0.35, 0.091}, range = 280, angle_max = math.rad(52), angle_min = math.rad(32) },
		},
	},
}
local add_aircraft_plain = add_aircraft
local function add_aircraft(t)
	local groups = t.lights_data.lights
	for g, lamps in pairs(TAIL_LIGHTS[t.Name]) do
		groups[g] = groups[g] or { typename = "collection", lights = {} }
		for _, l in ipairs(lamps) do table.insert(groups[g].lights, l) end
	end
	add_aircraft_plain(t)
end

local MODEL = {
	drogue_point = {-36.50, -5.58, 1.00},
	nose_depth = 5.27, main_depth = 5.22,
	nose_x = 20.30, main_x = -1.77, main_z = 5.335,
	center_x = -2.53,
	nose_stroke = {0.45, 0.40}, main_stroke = {0.60, 0.50},
	nose_wheel_d = 1.016, main_wheel_d = 1.32,
	nozzles = { {1.83, -2.781, -8.336}, {1.83, -2.781, 8.336}, {-25.70, 4.33, 0.00} },
	nozzle_d = 1.06,
	wing_tip_pos = {-11.60, 0.685, 25.214},
	wing_root_fire = {1.836, -1.357, 4.00}, wing_mid_fire = {-0.801, -0.854, 9.00}, belly_fire = {0.80, -1.80, 0.00},
	engine_fire = { {5.70, -2.801, 8.18}, {-21.20, 4.50, 0.60} },
	crew = { {26.05, 0.95, -0.55}, {26.05, 0.95, 0.55}, {24.90, 0.95, 0.50}, {-11.80, -2.35, 0.00} },
	length = 55.35, height = 17.70, wing_span = 50.41,
	cells = {
		{"COCKPIT", 20}, {"FUSELAGE_TOP", 7}, {"FUSELAGE_BOTTOM", 7}, {"TAIL_BOTTOM", 5},
		{"WING_L_IN", 20}, {"WING_R_IN", 20}, {"WING_L_OUT", 8}, {"WING_R_OUT", 8},
		{"ENGINE_L_VNUTR", 3}, {"ENGINE_R_VNUTR", 3}, {"ENGINE_L_VNESHN", 3},
		{"FIN_L_BOTTOM", 9}, {"STABILIZER_L_IN", 5}, {"STABILIZER_R_IN", 5},
		{"FRONT_GEAR_BOX", 5}, {"LEFT_GEAR_BOX", 5}, {"RIGHT_GEAR_BOX", 5},
	},
	lights = {
		beacon_top = {"BANO_5", 195}, beacon_belly = {"BANO_4", 194}, strobe_fin = {"BANO_3", 193},
		nav_tail = {"BANO_0", 192}, nav_left = {"BANO_1", 190}, nav_right = {"BANO_2", 191},
		land_left = {"MAIN_SPOT_PTR", 209}, land_right = {"RESERV_SPOT_PTR", 208},
	},
}

local M_EMPTY    = 109328.0
local M_MAX      = 267619.0
local M_FUEL     = M_MAX - M_EMPTY
local M_NOMINAL  = 190000.0
local WING_AREA  = 367.7
local H_MAX      = 12802.0
local MACH_MAX   = 0.89
local V_MAX      = 240.6
local V_CRUISE   = 225.0
local THRUST_N   = 3 * 52500 * 4.448222
local G          = 9.80665

local function thrust_row(mach, newton) return {mach, newton, newton} end

local function nozzle(pos, number)
	return { pos = pos, elevation = 0, diameter = MODEL.nozzle_d, exhaust_length_ab = 5.3, exhaust_length_ab_K = 0.7,
		smokiness_level = 0.03, engine_number = number }
end
local function mirror(p) return {p[1], p[2], -p[3]} end
local nozzles, crew, damage = {}, {}, {}
for i, p in ipairs(MODEL.nozzles) do nozzles[i] = nozzle(p, i) end
for i, p in ipairs(MODEL.crew) do crew[i] = { ejection_seat_name = 0, drop_canopy_name = 0, pos = p } end
for _, c in ipairs(MODEL.cells) do damage[c[1]] = { critical_damage = c[2], droppable = false } end
local L = MODEL.lights

local STROBES, SPOTS, NAVLIGHTS = 1, 2, 3

local KC10A = {
	Name        = 'V224_KC10A',
	DisplayName = _('KC-10A Extender (224)'),
	Picture     = "KC135.png",
	Rate        = "100",
	Shape       = "v224_kc10a",
	WorldID     = WSTYPE_PLACEHOLDER,

	shape_table_data = {
		{
			file        = 'v224_kc10a',
			life        = 18,
			vis         = 3,
			desrt       = 'kc-135-oblomok',
			fire        = {300, 2},
			username    = 'V224_KC10A',
			index       = WSTYPE_PLACEHOLDER,
			classname   = "lLandPlane",
			positioning = "BYNORMAL",
		},
		{ name = "kc-135-oblomok", file = "kc-135-oblomok", fire = {240, 2} },
	},

	net_animation = { 72, 950, 951, 952 },

	CanopyGeometry = makeAirplaneCanopyGeometry(LOOK_AVERAGE, LOOK_AVERAGE, LOOK_AVERAGE),
	mapclasskey    = "P0091000064",
	attribute      = { wsType_Air, wsType_Airplane, wsType_Cruiser, WSTYPE_PLACEHOLDER,
		"Tankers", "Refuelable", "Datalink", "Link16" },
	Categories     = { "{8A302789-A55D-4897-B647-66493FA6826F}", "Tanker" },
	EPLRS          = true,
	TACAN          = true,

	singleInFlight         = true,
	tanker_type            = 0,
	is_tanker              = true,
	refueling_points_count = 1,
	refueling_points = {
		[1] = { pos = MODEL.drogue_point, clientType = 3 },
	},

	length = MODEL.length, height = MODEL.height, wing_span = MODEL.wing_span, WingSpan = MODEL.wing_span, wing_area = WING_AREA,
	wing_tip_pos = MODEL.wing_tip_pos,
	RCS = 66, IR_emission_coeff = 3.95, IR_emission_coeff_ab = 0,
	brakeshute_name = 0, has_speedbrake = false, stores_number = 0, has_differential_stabilizer = false,

	M_empty = M_EMPTY, M_nominal = M_NOMINAL, M_max = M_MAX, M_fuel_max = M_FUEL, H_max = H_MAX,
	EmptyWeight = M_EMPTY, MaxFuelWeight = M_FUEL, MaxTakeOffWeight = M_MAX, MaxHeight = H_MAX, MaxSpeed = V_MAX * 3.6,
	average_fuel_consumption = 0.628,
	range = 7038,

	CAS_min = 51, V_opt = V_CRUISE, V_take_off = 74, V_land = 55,
	V_max_sea_level = V_MAX, V_max_h = V_MAX, Mach_max = MACH_MAX, Vy_max = 9.1,
	Ny_min = 0.5, Ny_max = 2.5, Ny_max_e = 2, AOA_take_off = 0.192, bank_angle_max = 30, flaps_maneuver = 0.5,

	tand_gear_max = 0.577,
	nose_gear_pos = { MODEL.nose_x, -(MODEL.nose_depth + MODEL.nose_stroke[2]), 0 },
	main_gear_pos = { MODEL.main_x, -(MODEL.main_depth + MODEL.main_stroke[2]), MODEL.main_z },
	nose_gear_wheel_diameter = MODEL.nose_wheel_d, main_gear_wheel_diameter = MODEL.main_wheel_d,
	nose_gear_amortizer_direct_stroke = 0, main_gear_amortizer_direct_stroke = 0,
	nose_gear_amortizer_reversal_stroke = -MODEL.nose_stroke[1], main_gear_amortizer_reversal_stroke = -MODEL.main_stroke[1],
	nose_gear_amortizer_normal_weight_stroke = -MODEL.nose_stroke[2], main_gear_amortizer_normal_weight_stroke = -MODEL.main_stroke[2],

	has_afteburner = false, engines_count = 3,
	thrust_sum_max = THRUST_N / G, thrust_sum_ab = THRUST_N / G,
	engines_nozzles = nozzles,

	crew_members = crew,
	mechanimations = "Default",

	radar_can_see_ground = true, detection_range_max = 0,
	Sensors = { RWR = "Abstract RWR" },
	passivCounterm = {
		CMDS_Edit = true, SingleChargeTotal = 150,
		chaff = {default = 60, increment = 30, chargeSz = 1},
		flare = {default = 90, increment = 30, chargeSz = 1},
	},
	Countermeasures = { IRCM = "AN/ALQ-157", DISPENSER = "AN/ALE-47" },
	Pylons = {},
	Tasks = { aircraft_task(Refueling) },
	DefaultTask = aircraft_task(Refueling),

	fires_pos = {
		[1] = MODEL.belly_fire,
		[2] = MODEL.wing_root_fire, [3] = mirror(MODEL.wing_root_fire), [4] = MODEL.wing_root_fire, [5] = mirror(MODEL.wing_root_fire),
		[6] = MODEL.wing_mid_fire, [7] = mirror(MODEL.wing_mid_fire),
		[8]  = MODEL.engine_fire[1], [9]  = mirror(MODEL.engine_fire[1]),
		[10] = MODEL.engine_fire[2], [11] = mirror(MODEL.engine_fire[2]),
	},
	Damage = verbose_to_dmg_properties(damage, {}),
	DamageParts = { [1] = "kc-135-oblomok-wing-r", [2] = "kc-135-oblomok-wing-l" },

	SFM_Data = {
		aerodynamics = {
			Cy0 = 0.122, Mzalfa = 4.355, Mzalfadt = 0.8, kjx = 2.75, kjz = 0.00125, Czbe = -0.0104,
			cx_gear = 0.0218, cx_flap = 0.061, cy_flap = 1, cx_brk = 0.045,
			table_data = {
				{0, 0.0164, 0.0782, 0.0561, 0, 0.28, 21, 1.61},
				{0.2, 0.0159, 0.079, 0.0559, 0, 0.69, 20.8, 1.61},
				{0.25, 0.0155, 0.0795, 0.0557, 0, 0.86, 20.7, 1.61},
				{0.3, 0.0153, 0.0801, 0.0556, 0, 1.02, 20.6, 1.61},
				{0.35, 0.0151, 0.0808, 0.0555, 0, 1.18, 18.8, 1.48},
				{0.4, 0.015, 0.0816, 0.0555, 0, 1.34, 17, 1.35},
				{0.45, 0.0149, 0.0826, 0.0554, 0, 1.49, 16.9, 1.35},
				{0.5, 0.0148, 0.0838, 0.0554, 0, 1.62, 15.9, 1.28},
				{0.55, 0.0148, 0.0852, 0.0554, 0, 1.62, 13.6, 1.11},
				{0.6, 0.0148, 0.0868, 0.0554, 0, 1.62, 11.1, 0.91},
				{0.65, 0.0148, 0.0886, 0.0553, 0.0001, 1.62, 9.8, 0.82},
				{0.7, 0.0148, 0.0908, 0.0552, 0.0013, 1.62, 9.6, 0.81},
				{0.75, 0.0148, 0.0933, 0.0567, 0.0009, 1.62, 9.2, 0.8},
				{0.8, 0.0151, 0.0963, 0.0588, 0, 1.62, 8.6, 0.76},
				{0.84, 0.0158, 0.0991, 0.0526, 0.0367, 1.62, 7.8, 0.7},
				{0.88, 0.0167, 0.0991, 0.0407, 0.1992, 1.62, 6.9, 0.61},
				{0.92, 0.0128, 0.0991, 0.2062, 0, 1.62, 5.8, 0.5},
				{1, 0.0663, 0.0991, 0.0568, 0, 1.62, 5.8, 0.5},
				{1.2, 0.0663, 0.0991, 0.0552, 0, 1.62, 5.8, 0.5},
			},
		},
		engine = {
			Nmg = 60, MinRUD = 0, MaxRUD = 1, MaksRUD = 1, ForsRUD = 1, type = "TurboJet",
			hMaxEng = 14.1, dcx_eng = 0.0074, cemax = 0.97, cefor = 0.97,
			dpdh_m = 13520, dpdh_f = 13520,
			table_data = {
				thrust_row(0, 700595),
				thrust_row(0.2, 573400),
				thrust_row(0.25, 549200),
				thrust_row(0.3, 525000),
				thrust_row(0.35, 470700),
				thrust_row(0.4, 408500),
				thrust_row(0.45, 356500),
				thrust_row(0.5, 324200),
				thrust_row(0.55, 310400),
				thrust_row(0.6, 304700),
				thrust_row(0.65, 300900),
				thrust_row(0.7, 299400),
				thrust_row(0.75, 298200),
				thrust_row(0.8, 297100),
				thrust_row(0.86, 295800),
				thrust_row(1, 282000),
				thrust_row(1.2, 253800),
			},
		},
	},

	lights_data = {
		typename = "collection",
		lights = {
			[STROBES] = { typename = "collection", lights = {
				{ typename = "natostrobelight", connector = L.beacon_top[1], argument_1 = L.beacon_top[2], period = 1.2, color = {1, 0.1, 0.05} },
				{ typename = "natostrobelight", connector = L.beacon_belly[1], argument_1 = L.beacon_belly[2], period = 1.2, phase_shift = 0.5, color = {1, 0.1, 0.05} },
				{ typename = "natostrobelight", connector = L.strobe_fin[1], argument_1 = L.strobe_fin[2], period = 1.6, color = {1, 1, 1} },
			} },
			[SPOTS] = { typename = "collection", lights = {
				{ typename = "spotlight", connector = L.land_left[1], argument = L.land_left[2] },
				{ typename = "spotlight", connector = L.land_right[1], argument = L.land_right[2] },
			} },
			[NAVLIGHTS] = { typename = "collection", lights = {
				{ typename = "omnilight", connector = L.nav_tail[1], color = {1, 1, 1}, argument = L.nav_tail[2] },
				{ typename = "omnilight", connector = L.nav_left[1], color = {0.99, 0.11, 0.3}, argument = L.nav_left[2] },
				{ typename = "omnilight", connector = L.nav_right[1], color = {0, 0.894, 0.6}, argument = L.nav_right[2] },
			} },
		},
	},
}

add_aircraft(KC10A)

do
local MODEL = {
	boom_point = {-26.790, -7.900, 0.000},
	receptacle = {24.925, 2.306, 0.000},
	nose_depth = 5.27, main_depth = 5.22,
	nose_x = 20.30, main_x = -1.77, main_z = 5.335,
	center_x = -2.53,
	nose_stroke = {0.45, 0.40}, main_stroke = {0.60, 0.50},
	nose_wheel_d = 1.016, main_wheel_d = 1.32,
	nozzles = { {1.83, -2.781, -8.336}, {1.83, -2.781, 8.336}, {-25.70, 4.33, 0.00} },
	nozzle_d = 1.06,
	wing_tip_pos = {-11.60, 0.685, 25.214},
	wing_root_fire = {1.836, -1.357, 4.00}, wing_mid_fire = {-0.801, -0.854, 9.00}, belly_fire = {0.80, -1.80, 0.00},
	engine_fire = { {5.70, -2.801, 8.18}, {-21.20, 4.50, 0.60} },
	crew = { {26.05, 0.95, -0.55}, {26.05, 0.95, 0.55}, {24.90, 0.95, 0.50}, {-11.80, -2.35, 0.00} },
	length = 55.35, height = 17.70, wing_span = 50.41,
	cells = {
		{"COCKPIT", 20}, {"FUSELAGE_TOP", 7}, {"FUSELAGE_BOTTOM", 7}, {"TAIL_BOTTOM", 5},
		{"WING_L_IN", 20}, {"WING_R_IN", 20}, {"WING_L_OUT", 8}, {"WING_R_OUT", 8},
		{"ENGINE_L_VNUTR", 3}, {"ENGINE_R_VNUTR", 3}, {"ENGINE_L_VNESHN", 3},
		{"FIN_L_BOTTOM", 9}, {"STABILIZER_L_IN", 5}, {"STABILIZER_R_IN", 5},
		{"FRONT_GEAR_BOX", 5}, {"LEFT_GEAR_BOX", 5}, {"RIGHT_GEAR_BOX", 5},
	},
	lights = {
		beacon_top = {"BANO_5", 195}, beacon_belly = {"BANO_4", 194}, strobe_fin = {"BANO_3", 193},
		nav_tail = {"BANO_0", 192}, nav_left = {"BANO_1", 190}, nav_right = {"BANO_2", 191},
		land_left = {"MAIN_SPOT_PTR", 209}, land_right = {"RESERV_SPOT_PTR", 208},
	},
}

local M_EMPTY    = 109328.0
local M_MAX      = 267619.0
local M_FUEL     = M_MAX - M_EMPTY
local M_NOMINAL  = 190000.0
local WING_AREA  = 367.7
local H_MAX      = 12802.0
local MACH_MAX   = 0.89
local V_MAX      = 240.6
local V_CRUISE   = 225.0
local THRUST_N   = 3 * 52500 * 4.448222
local G          = 9.80665

local function thrust_row(mach, newton) return {mach, newton, newton} end

local function nozzle(pos, number)
	return { pos = pos, elevation = 0, diameter = MODEL.nozzle_d, exhaust_length_ab = 5.3, exhaust_length_ab_K = 0.7,
		smokiness_level = 0.03, engine_number = number }
end
local function mirror(p) return {p[1], p[2], -p[3]} end
local nozzles, crew, damage = {}, {}, {}
for i, p in ipairs(MODEL.nozzles) do nozzles[i] = nozzle(p, i) end
for i, p in ipairs(MODEL.crew) do crew[i] = { ejection_seat_name = 0, drop_canopy_name = 0, pos = p } end
for _, c in ipairs(MODEL.cells) do damage[c[1]] = { critical_damage = c[2], droppable = false } end
local L = MODEL.lights

local STROBES, SPOTS, NAVLIGHTS = 1, 2, 3

local KC10A = {
	Name        = 'V224_KC10A_BOOM',
	DisplayName = _('KC-10A Extender boom (224)'),
	Picture     = "KC135.png",
	Rate        = "100",
	Shape       = "v224_kc10a_boom",
	WorldID     = WSTYPE_PLACEHOLDER,

	shape_table_data = {
		{
			file        = 'v224_kc10a_boom',
			life        = 18,
			vis         = 3,
			desrt       = 'kc-135-oblomok',
			fire        = {300, 2},
			username    = 'V224_KC10A_BOOM',
			index       = WSTYPE_PLACEHOLDER,
			classname   = "lLandPlane",
			positioning = "BYNORMAL",
		},
		{ name = "kc-135-oblomok", file = "kc-135-oblomok", fire = {240, 2} },
	},

	CanopyGeometry = makeAirplaneCanopyGeometry(LOOK_AVERAGE, LOOK_AVERAGE, LOOK_AVERAGE),
	mapclasskey    = "P0091000064",
	attribute      = { wsType_Air, wsType_Airplane, wsType_Cruiser, WSTYPE_PLACEHOLDER,
		"Tankers", "Refuelable", "Datalink", "Link16" },
	Categories     = { "{8A302789-A55D-4897-B647-66493FA6826F}", "Tanker" },
	EPLRS          = true,
	TACAN          = true,

	singleInFlight         = true,
	tanker_type            = 1,
	is_tanker              = 1,
	refueling_points_count = 1,
	air_refuel_receptacle_pos = MODEL.receptacle,
	refueling_points = {
		[1] = { pos = MODEL.boom_point, clientType = 3 },
	},

	length = MODEL.length, height = MODEL.height, wing_span = MODEL.wing_span, WingSpan = MODEL.wing_span, wing_area = WING_AREA,
	wing_tip_pos = MODEL.wing_tip_pos,
	RCS = 66, IR_emission_coeff = 3.95, IR_emission_coeff_ab = 0,
	brakeshute_name = 0, has_speedbrake = false, stores_number = 0, has_differential_stabilizer = false,

	M_empty = M_EMPTY, M_nominal = M_NOMINAL, M_max = M_MAX, M_fuel_max = M_FUEL, H_max = H_MAX,
	EmptyWeight = M_EMPTY, MaxFuelWeight = M_FUEL, MaxTakeOffWeight = M_MAX, MaxHeight = H_MAX, MaxSpeed = V_MAX * 3.6,
	average_fuel_consumption = 0.628,
	range = 7038,

	CAS_min = 51, V_opt = V_CRUISE, V_take_off = 74, V_land = 55,
	V_max_sea_level = V_MAX, V_max_h = V_MAX, Mach_max = MACH_MAX, Vy_max = 9.1,
	Ny_min = 0.5, Ny_max = 2.5, Ny_max_e = 2, AOA_take_off = 0.192, bank_angle_max = 30, flaps_maneuver = 0.5,

	tand_gear_max = 0.577,
	nose_gear_pos = { MODEL.nose_x, -(MODEL.nose_depth + MODEL.nose_stroke[2]), 0 },
	main_gear_pos = { MODEL.main_x, -(MODEL.main_depth + MODEL.main_stroke[2]), MODEL.main_z },
	nose_gear_wheel_diameter = MODEL.nose_wheel_d, main_gear_wheel_diameter = MODEL.main_wheel_d,
	nose_gear_amortizer_direct_stroke = 0, main_gear_amortizer_direct_stroke = 0,
	nose_gear_amortizer_reversal_stroke = -MODEL.nose_stroke[1], main_gear_amortizer_reversal_stroke = -MODEL.main_stroke[1],
	nose_gear_amortizer_normal_weight_stroke = -MODEL.nose_stroke[2], main_gear_amortizer_normal_weight_stroke = -MODEL.main_stroke[2],

	has_afteburner = false, engines_count = 3,
	thrust_sum_max = THRUST_N / G, thrust_sum_ab = THRUST_N / G,
	engines_nozzles = nozzles,

	crew_members = crew,
	mechanimations = "Default",

	radar_can_see_ground = true, detection_range_max = 0,
	Sensors = { RWR = "Abstract RWR" },
	passivCounterm = {
		CMDS_Edit = true, SingleChargeTotal = 150,
		chaff = {default = 60, increment = 30, chargeSz = 1},
		flare = {default = 90, increment = 30, chargeSz = 1},
	},
	Countermeasures = { IRCM = "AN/ALQ-157", DISPENSER = "AN/ALE-47" },
	Pylons = {},
	Tasks = { aircraft_task(Refueling) },
	DefaultTask = aircraft_task(Refueling),

	fires_pos = {
		[1] = MODEL.belly_fire,
		[2] = MODEL.wing_root_fire, [3] = mirror(MODEL.wing_root_fire), [4] = MODEL.wing_root_fire, [5] = mirror(MODEL.wing_root_fire),
		[6] = MODEL.wing_mid_fire, [7] = mirror(MODEL.wing_mid_fire),
		[8]  = MODEL.engine_fire[1], [9]  = mirror(MODEL.engine_fire[1]),
		[10] = MODEL.engine_fire[2], [11] = mirror(MODEL.engine_fire[2]),
	},
	Damage = verbose_to_dmg_properties(damage, {}),
	DamageParts = { [1] = "kc-135-oblomok-wing-r", [2] = "kc-135-oblomok-wing-l" },

	SFM_Data = {
		aerodynamics = {
			Cy0 = 0.122, Mzalfa = 4.355, Mzalfadt = 0.8, kjx = 2.75, kjz = 0.00125, Czbe = -0.0104,
			cx_gear = 0.0218, cx_flap = 0.061, cy_flap = 1, cx_brk = 0.045,
			table_data = {
				{0, 0.0164, 0.0782, 0.0561, 0, 0.28, 21, 1.61},
				{0.2, 0.0159, 0.079, 0.0559, 0, 0.69, 20.8, 1.61},
				{0.25, 0.0155, 0.0795, 0.0557, 0, 0.86, 20.7, 1.61},
				{0.3, 0.0153, 0.0801, 0.0556, 0, 1.02, 20.6, 1.61},
				{0.35, 0.0151, 0.0808, 0.0555, 0, 1.18, 18.8, 1.48},
				{0.4, 0.015, 0.0816, 0.0555, 0, 1.34, 17, 1.35},
				{0.45, 0.0149, 0.0826, 0.0554, 0, 1.49, 16.9, 1.35},
				{0.5, 0.0148, 0.0838, 0.0554, 0, 1.62, 15.9, 1.28},
				{0.55, 0.0148, 0.0852, 0.0554, 0, 1.62, 13.6, 1.11},
				{0.6, 0.0148, 0.0868, 0.0554, 0, 1.62, 11.1, 0.91},
				{0.65, 0.0148, 0.0886, 0.0553, 0.0001, 1.62, 9.8, 0.82},
				{0.7, 0.0148, 0.0908, 0.0552, 0.0013, 1.62, 9.6, 0.81},
				{0.75, 0.0148, 0.0933, 0.0567, 0.0009, 1.62, 9.2, 0.8},
				{0.8, 0.0151, 0.0963, 0.0588, 0, 1.62, 8.6, 0.76},
				{0.84, 0.0158, 0.0991, 0.0526, 0.0367, 1.62, 7.8, 0.7},
				{0.88, 0.0167, 0.0991, 0.0407, 0.1992, 1.62, 6.9, 0.61},
				{0.92, 0.0128, 0.0991, 0.2062, 0, 1.62, 5.8, 0.5},
				{1, 0.0663, 0.0991, 0.0568, 0, 1.62, 5.8, 0.5},
				{1.2, 0.0663, 0.0991, 0.0552, 0, 1.62, 5.8, 0.5},
			},
		},
		engine = {
			Nmg = 60, MinRUD = 0, MaxRUD = 1, MaksRUD = 1, ForsRUD = 1, type = "TurboJet",
			hMaxEng = 14.1, dcx_eng = 0.0074, cemax = 0.97, cefor = 0.97,
			dpdh_m = 13520, dpdh_f = 13520,
			table_data = {
				thrust_row(0, 700595),
				thrust_row(0.2, 573400),
				thrust_row(0.25, 549200),
				thrust_row(0.3, 525000),
				thrust_row(0.35, 470700),
				thrust_row(0.4, 408500),
				thrust_row(0.45, 356500),
				thrust_row(0.5, 324200),
				thrust_row(0.55, 310400),
				thrust_row(0.6, 304700),
				thrust_row(0.65, 300900),
				thrust_row(0.7, 299400),
				thrust_row(0.75, 298200),
				thrust_row(0.8, 297100),
				thrust_row(0.86, 295800),
				thrust_row(1, 282000),
				thrust_row(1.2, 253800),
			},
		},
	},

	lights_data = {
		typename = "collection",
		lights = {
			[STROBES] = { typename = "collection", lights = {
				{ typename = "natostrobelight", connector = L.beacon_top[1], argument_1 = L.beacon_top[2], period = 1.2, color = {1, 0.1, 0.05} },
				{ typename = "natostrobelight", connector = L.beacon_belly[1], argument_1 = L.beacon_belly[2], period = 1.2, phase_shift = 0.5, color = {1, 0.1, 0.05} },
				{ typename = "natostrobelight", connector = L.strobe_fin[1], argument_1 = L.strobe_fin[2], period = 1.6, color = {1, 1, 1} },
			} },
			[SPOTS] = { typename = "collection", lights = {
				{ typename = "spotlight", connector = L.land_left[1], argument = L.land_left[2] },
				{ typename = "spotlight", connector = L.land_right[1], argument = L.land_right[2] },
			} },
			[NAVLIGHTS] = { typename = "collection", lights = {
				{ typename = "omnilight", connector = L.nav_tail[1], color = {1, 1, 1}, argument = L.nav_tail[2] },
				{ typename = "omnilight", connector = L.nav_left[1], color = {0.99, 0.11, 0.3}, argument = L.nav_left[2] },
				{ typename = "omnilight", connector = L.nav_right[1], color = {0, 0.894, 0.6}, argument = L.nav_right[2] },
			} },
		},
	},
}

add_aircraft(KC10A)
end

plugin_done()
