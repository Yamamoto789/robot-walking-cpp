#include "Scenarios.hpp"
#include <string>
#include "Plant.hpp"
#include <cstdio>

// Record the identical throttle schedule used by the GLB sprint clips.
// Sample after the integration step and keep the header units explicit.
int main(int argc,char** argv) {
    if(argc==2 && std::string(argv[1])=="--faults") {
        std::puts("case,time_s,speed_kmh,tilt_deg,kinetic_kJ,peak_impulse_kNs,section_MPa,"
                  "left_knee_damage,rail_MPa,leak_L_s,lost_L,isolated,soil_damage,peak_sink_mm,"
                  "failure,resting,beam_mm,self_impulse_kNs,panel_travel_m,soil_volume_m3,armour_sink_mm");
        for(int i=0;i<4;++i) {
            if(!initialize_walk()) return 1;
            float peak=0;
            for(int tick=0;tick<scenarios::ticks;++tick) {
                scenarios::step(scenarios::Case(i),tick);
                const auto& p=current_plant();
                peak=std::max({peak,p.sink[0],p.sink[1]});
                std::printf("%s,%.6f",scenarios::names[i],(tick+1.)/motion::hz);
                for(float value:{3.6f*p.speed,p.tilt,p.kineticKJ,p.impactKNs,
                                 p.sections[p.critical].equivalentMPa,p.sections[1].damage,
                                 p.pressure,1000*p.leakFlow,p.lostLitres,float(p.isolated),
                                 p.groundDamage,1000*peak})
                    std::printf(",%.6f",value);
                std::printf(",%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f\n",int(p.failure),int(p.resting),
                            p.sections[p.critical].deflectionMM,p.selfImpulse,p.fragmentTravel,
                            p.soil.volume,p.soil.deepest*1000);
            }
        }
        return std::fflush(stdout)==0 ? 0 : 1;
    }
    if(argc!=1) return 2;
    std::puts("case,time_s,speed_kmh,travel_m,pressure_MPa,pump_L_s,hydraulic_kW,motor_kW,"
              "torque_shortfall_fraction,kinetic_kJ,left_kPa,right_kPa,left_sink_mm,right_sink_mm,"
              "left_knee_request_kNm,left_knee_motor_kNm,left_knee_assist_kNm,"
              "right_knee_request_kNm,right_knee_motor_kNm,right_knee_assist_kNm");
    for(auto config : {PlantConfig{},PlantConfig{Terrain::Gravel},PlantConfig{Terrain::Clay},
                       PlantConfig{Terrain::Deck,.25f,0}}) {
        if(!initialize_walk()) return 1;
        configure_plant(config);
        const char* name=config.motor<1 ? "ReducedPower" : config.terrain==Terrain::Deck ?
                         "Deck" : config.terrain==Terrain::Gravel ? "Gravel" : "Clay";
        for(int tick=0;tick<motion::ticks;++tick) {
            const auto m=motion::input(tick,false);
            update_model(m.dx,m.dz,1.f/motion::hz,m.sprint);
            const auto& p=current_plant();
            std::printf("%s,%.6f",name,(tick+1.)/motion::hz);
            for(float value:{3.6f*p.speed,p.travel,p.pressure,p.pumpFlow*1000,p.hydraulicKW,
                             p.motorKW,p.shortage,p.kineticKJ,p.stress[0],p.stress[1],
                             p.sink[0]*1000,p.sink[1]*1000})
                std::printf(",%.6f",value);
            for(int knee:{7,12}) {
                const auto& drive=p.drive[knee];
                std::printf(",%.6f,%.6f,%.6f",drive.demand,drive.motor,drive.hydraulic);
            }
            std::puts("");
        }
    }
    return std::fflush(stdout)==0 ? 0 : 1;
}
