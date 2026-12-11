/***************************************************************************
This file is part of the Apollo/Shuttle Flight Design System

Copyright (C) 2024 Niklas Beug

This program is free software: you can redistribute it and/or modify it under the terms of
the GNU General Public License as published by the Free Software Foundation, version 3.

This program is distributed in the hope that it will be useful, but WITHOUT ANY
WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A
PARTICULAR PURPOSE. See the GNU General Public License for more details.

You should have received a copy of the GNU General Public License along with this
program. If not, see <https://www.gnu.org/licenses/>.

**************************************************************************/

#pragma once

#include <vector>
#include <string>
#include "OrbMech.h"
#include <array>

namespace OMP
{
	// CONSTANTS
	const unsigned MAX_MANEUVERS = 40U;
	const unsigned MAX_MANEUVERNAMELENGTH = 10U;
	const unsigned MAX_SECONDARIES = 9U;

	class OMPDefs
	{
	public:
		typedef enum { NOMAN, APSO, CIRC, DVPY, DVYP, EXDV, HA, HASH, LSDV, NOSH, PC, NC, NCC, NH, NHRD, NPC, NS, NSR, SOI, SOM, SOR, TPF, TPI, TPM } MANTYPE;
		typedef enum { NOTHR, THRES_APS, THRES_CAN, THRES_DLT, THRES_DT, THRES_DTL, THRES_M, THRES_REV, THRES_T, THRES_N, THRES_WT } THRESHOLD;
		typedef enum {
			NOSEC, A, ALT, APO, SEC_APS, ARG, ASC, CN, DEC, DSC, EL, LAT, LON, N, NA, NP, OPT, P, PER, RAS, TGTA, TGTP, U,
			LITI, LITM, LITO, NITI, NITM, NITO, CXYZ, DH, DNOD, DPC, DR, DV, DVLS, DVLV, HD, ITSR, MREV, SEC_NULL, PHA, PIT, VFIL, WEDG, YAW, ELA
		} SECONDARIES;
	};

	// CONVERSIONS
	// MANTYPE to string
	std::string GetOPMManeuverType(OMPDefs::MANTYPE type);
	// String to MANTYPE
	OMPDefs::MANTYPE GetOPMManeuverType(std::string buf);
	// THRESHOLD to string
	std::string GetOPMManeuverThreshold(OMP::OMPDefs::THRESHOLD type);
	// String to THRESHOLD
	OMP::OMPDefs::THRESHOLD GetOPMThresholdType(std::string buf);
	// SECONDARIES to string
	std::string GetSecondaryName(OMP::OMPDefs::SECONDARIES sec);
	// String to SECONDARIES
	OMP::OMPDefs::SECONDARIES GetSecondaryType(std::string buf);

	// TABLES IN STRING FORM
	struct SecondaryInput
	{
		std::string type;
		std::string value;
	};

	struct ManeuverConstraintsInput
	{
		std::string name;			// Maneuver name
		std::string type;			// Maneuver type
		std::string thresholdType;	// Threshold type
		std::string thresholdValue; // Value associated with threshold
		std::array<SecondaryInput, MAX_SECONDARIES> secondaries{};
	};

	struct ManeuverConstraintsTableHeader
	{
		std::string name = "(null)";	// Name of Maneuver Constraints Table
		std::string comment = "(null)";	// Comment about MCT
	};

	struct ManeuverConstraintsTableInput
	{
		ManeuverConstraintsTableHeader header;
		std::vector<ManeuverConstraintsInput> table;
	};

	// TABLES IN INTERNAL FORMAT

	struct SecData
	{
		OMPDefs::SECONDARIES type = OMPDefs::SECONDARIES::NOSEC;
		double value = 0.0;
	};

	struct ManeuverConstraints
	{
		std::string name;
		OMPDefs::MANTYPE type;
		OMPDefs::THRESHOLD threshold;
		double thresh_num = 0.0;	//time, delta time or revs
		std::vector<SecData> secondaries;
	};

	// Parsed MCT
	struct ManeuverConstraintsTableParsed
	{
		ManeuverConstraintsTableHeader Header;
		std::vector<ManeuverConstraints> Table;
	};

	struct ITERCONSTR
	{
		int type = 0;			//type of iterator (1 = NC, 2 = NH, 3 = NPC)
		unsigned man = 0;		//maneuver that is applying the DV
		unsigned constr = 0;	//maneuver for which the constraint is applied
		int constrtype = 0;		//For NC: 1 = DR, 2 = PHA, 3 = ELA
		double value = 0.0;		//Value of the constraint
	};

	struct ITERSTATE
	{
		int s_F = 0;
		double p_H = 0.0;
		double c_I = 0.0;
		double dv = 0.0;
		double dvo = 0.0;
		double err = 0.0;
		double erro = 0.0;
		bool converged = false;
	};

	struct MANEUVER
	{
		std::string name;
		double TIG_GMT;
		VECTOR3 dV_LVLH;
		OMPDefs::MANTYPE type;
	};

	struct MANEVALDATA
	{
		MANEVALDATA();

		std::string type;
		std::string name;
		double DVMag;
		double GMTIG;
		double METIG;
		double DT;
		VECTOR3 DV;
		double HA;
		double HP;
		double DH;
		double RANGE;
		double PHASE;
		bool noon;
		double TTN;
		double Y;
		double Ydot;
		bool sunrise;
		double TTS;

		// Additional data
		bool ChaserMan; //true = chaser, false = target
		OrbMech::StateVector sv_before;
		VECTOR3 V_after;
	};

	struct MANEVALTABLE
	{
		MANEVALTABLE();

		//Header

		// Name of Maneuver Evaluation Table
		std::string Name;
		// Comment about MET
		std::string Comment;
		// Chaser state vector GMT
		double GMT_C;
		// Targer state vector GMT
		double GMT_T;
		// Total plan DV magnitude for the chaser
		double DVtot_C;
		// Total plan DV magnitude for the target
		double DVtot_T;
		// Total accumulated chaser DV
		VECTOR3 dv_C;
		// Total accumulated target DV
		VECTOR3 dv_T;

		std::vector<MANEVALDATA> Maneuvers;
	};

	struct OMPInputs
	{
		//Input state vectors
		OrbMech::StateVector CHASER;
		OrbMech::StateVector TARGET;
		//Table with maneuver constraints
		ManeuverConstraintsTableParsed ManeuverConstraintsTable;
		//Data for the evaluation table
		std::string ProjectFolder, OMPChaserFile, OMPTargetFile, OMPMCTFile;
		//Write output print
		bool PRINT = true;
		//Write output plot
		bool PLOT = false;
		// Write debug output
		bool DEBUG = false;
	};

	struct OMPOutputs
	{
		MANEVALTABLE ManeuverEvaluationTable;
		int Error;
		std::string ErrorMessage;
		std::vector<std::vector<std::string>> OutputPrint;
		std::vector<std::string> DebugOutput;
	};

	struct OMPVariablesTable
	{
		OMPVariablesTable();

		double ISP[5];
		double RangeTolerance;
	};

	class OrbitalManeuverProcessor
	{
	public:
		OrbitalManeuverProcessor(OrbMech::GlobalConstants& cnst, OrbMech::SessionConstants& scnst);

		// PARSING
		// Convert vector of MCT file lines to string format
		static int ConvertFileToMCTStrings(const std::vector<std::string> &file, ManeuverConstraintsTableInput&tab);
		// Convert MCT string format to file format
		static int ConvertMCTStringsToFile(const ManeuverConstraintsTableInput& tab, std::vector<std::string>& file);

		//Parse input to internal format
		bool ParseManeuverConstraintsTable(const ManeuverConstraintsTableInput& tab_in, ManeuverConstraintsTableParsed& tab_out, std::string &errormessage);
		
		//Run OMP
		void Calculate(const OMPInputs& in, OMPOutputs &out);
	protected:
		int CalculateOMPPlan(const OMPInputs& in);
		void Init(const OMPInputs& in);
		int ProcessIterators();
		int ProcessManeuverConstraints();
		int ProcessTIGModifiers();
		int UpdateToThreshold();
		int UpdateToModfiedTIG();
		int RunIterators();
		int ApplyManeuver();
		bool IsOMPConverged() const;
		void CalculateManeuverEvalTable(OrbMech::StateVector sv_A0, OrbMech::StateVector sv_P0);
		void PrintManeuverEvaluationTable();
		void GetOMPError(int err, std::string& buf, unsigned int i = 0, unsigned int j = 0);

		//Trajectory propagation
		int coast_auto(OrbMech::StateVector sv0, double dt, OrbMech::StateVector& sv1);
		int DeltaOrbitsAuto(OrbMech::StateVector sv0, double M, OrbMech::StateVector& sv1);
		int GeneralTrajectoryPropagation(OrbMech::StateVector sv0, int opt, double param, double DN, OrbMech::StateVector& sv1);
		int timetoapo_auto(OrbMech::StateVector sv_A, double revs, OrbMech::StateVector& sv_out);
		int timetoperi_auto(OrbMech::StateVector sv_A, double revs, OrbMech::StateVector& sv_out);
		int FindCommonNode(OrbMech::StateVector sv_A, OrbMech::StateVector sv_P, VECTOR3& u_d, double& dt);
		int FindNthApsidalCrossingAuto(OrbMech::StateVector sv0, double N, OrbMech::StateVector& sv_out);
		int FindOptimumNodeShiftPoint(OrbMech::StateVector sv0, double dh, OrbMech::StateVector& sv_out);
		// Search for input elevation angle
		int TELEV(OrbMech::StateVector sv_A, OrbMech::StateVector sv_P, double e_L, OrbMech::StateVector& sv_A2);
		int SEARMT(OrbMech::StateVector sv0, int opt, double val, OrbMech::StateVector& sv1);
		int PositionMatch(OrbMech::StateVector sv_A, OrbMech::StateVector sv_P, OrbMech::StateVector& sv_P2);
		int QRDTPI(OrbMech::StateVector sv_P, double dh, double E_L, OrbMech::StateVector& sv_P2);

		//TIG modifiers
		int Sunrise(OrbMech::StateVector sv0, bool rise, bool midnight, OrbMech::StateVector& sv1);
		int FindOrbitalSunriseRelativeTime(OrbMech::StateVector sv0, bool sunrise, double dt1, OrbMech::StateVector& sv_out);
		int FindOrbitalMidnightRelativeTime(OrbMech::StateVector sv0, bool midnight, double dt1, OrbMech::StateVector& sv_out);

		//Maneuvers
		bool HeightManeuverAuto(OrbMech::StateVector sv_A, double r_D, bool horizontal, VECTOR3& DV);
		int Lambert(OrbMech::StateVector sv_A1, VECTOR3 RP2_off, double dt, VECTOR3& V_A1_apo);
		int SOIManeuver(OrbMech::StateVector sv_A1, OrbMech::StateVector sv_P, double dt, VECTOR3 off, VECTOR3& DV);
		int SORManeuver(OrbMech::StateVector sv_A1, OrbMech::StateVector sv_P, VECTOR3 off, VECTOR3& DV);
		VECTOR3 NPCManeuver(OrbMech::StateVector sv_A, VECTOR3 H_P) const;
		double CalculateYDot(VECTOR3 V_A, VECTOR3 R_P, VECTOR3 V_P) const;
		int NSRManeuver(OrbMech::StateVector sv_A, OrbMech::StateVector sv_P, VECTOR3& DV_LVLH);
		VECTOR3 NodeShiftManeuver(OrbMech::StateVector sv0, double dh_D) const;
		VECTOR3 PlaneChangeManeuver(OrbMech::StateVector sv0, double dw_D) const;

		//Utilities
		double GMTfromGET(double get) const;
		double GETfromGMT(double gmt) const;
		OrbMech::StateVector ApplyLVLHManeuver(OrbMech::StateVector sv0, VECTOR3 DV_LVLH, int ThrustProfile, bool forwards = true) const;

		static int GetOMPThresholdValue(std::string buf, OMP::OMPDefs::THRESHOLD type, double& val);

		void ApsidesMagnitudeDetermination(OrbMech::StateVector sv0, double& HA, double& HP) const; //Apogee/Perigee Magnitude Determination

		// INPUTS
		OrbMech::StateVector sv_chaser;
		OrbMech::StateVector sv_target;
		ManeuverConstraintsTableParsed ManeuverConstraintsTable;
		std::string ProjectFolder, OMPChaserFile, OMPTargetFile, OMPMCTFile;

		// INTERNAL

		struct OMPManeuverArray
		{
			OMPManeuverArray()
			{
				ChaserMan = true;
				ThrustProfile = 0;
				dv_table = add_constraint = _V(0, 0, 0);
			}

			//Active vehicle for the maneuver
			bool ChaserMan;
			//Thrust profile (0-4) for the maneuver
			int ThrustProfile;
			//Chaser state vector at threshold time
			OrbMech::StateVector sv_A_threshold;
			//Target state vector at threshold time
			//Chaser state vector at TIG, before maneuver
			OrbMech::StateVector sv_A_bef_table;
			//Chaser state vector at TIG, after maneuver
			OrbMech::StateVector sv_A_aft_table;
			//Target state vector at TIG, before maneuver
			OrbMech::StateVector sv_P_bef_table;
			//Target state vector at TIG, after maneuver
			OrbMech::StateVector sv_P_aft_table;
			//LVLH Delta V of maneuver
			VECTOR3 dv_table;
			//The secondary constraint for TIG
			SecData tigmodifiers;
			//Additional constraints for the maneuver
			VECTOR3 add_constraint;
		};

		int Error;
		//Current maneuver counter
		unsigned int CurMan;
		size_t TAB;
		std::vector<ITERCONSTR> iterators;
		OrbMech::StateVector sv_cur, sv_P_cur;
		std::vector<OMPManeuverArray> ManeuverData;

		//Phantom state vector for the NPC maneuver
		OrbMech::StateVector sv_phantom;
		//Vector of iterations
		std::vector<ITERSTATE> iterstate;
		//Flag set by RunIterators if the iteration has to step back to an earlier maneuver
		bool recycle;
		//Table of maneuver definitions for generating the evaluation table
		std::vector<MANEUVER> ManeuverTable;
		std::vector<std::vector<std::string>> OutputPrint;
		// Write debug output
		bool DEBUG;
		// Debug data
		std::vector<std::string> DebugOutput;
		// Char buffer
		char Buffer[256];
		// GMT of last state vector propagation, for error code 1001
		double GMTTEMP;

		// OUTPUTS
		MANEVALTABLE ManeuverEvaluationTable;

		// CONSTANTS
		OrbMech::GlobalConstants& constants;
		OrbMech::SessionConstants& sesconst;
		OMPVariablesTable ompvariables;
	};

}