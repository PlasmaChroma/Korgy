#include "../plugin.hpp"
#include "Voice.hpp"
#include <sstream>

using namespace rack;

namespace {

struct Part {
    int id;
    float x, y;
    const char* title;
    const char* kind;
    int lo, hi, initial, arc;
    const char* choices;

    Vec center() const { return mm2px(Vec(x, y)); }
};

#include "layout.inc"

std::shared_ptr<window::Svg> artwork(const std::string& name) {
    return window::Svg::load(asset::plugin(pluginInstance, "res/MS20/" + name + ".svg"));
}

struct Kit : Module {
    Kit() {
        lightClock.setDivision(32);
        config(NUM_PARAMS, NUM_INPUTS, NUM_OUTPUTS, NUM_LAMPS);
        for (auto& p : paramParts) {
            if (*p.choices) {
                std::istringstream in(p.choices);
                std::vector<std::string> options;
                for (std::string word; std::getline(in, word, '|');)
                    options.push_back(word);
                configSwitch(p.id, p.lo, p.hi, p.initial, p.title, options);
            }
            else if (p.id == TRIG_SW_PARAM)
                configButton(p.id, p.title);
            else {
                // The photo has the ESP controls parked at zero. Start with a
                // useful passband, unity pitch scaling and audible master level.
                int initial = p.initial;
                if (p.id == VOLUME_PARAM || p.id == ESP_HIGH_CUT_FREQ_PARAM)
                    initial = 8;
                if (p.id == ESP_CV_ADJUST_PARAM || p.id == ESP_SIGNAL_LEVEL_PARAM)
                    initial = 5;
                if (p.id == ESP_THRESHOLD_LEVEL_PARAM)
                    initial = 3;
                configParam(p.id, p.lo, p.hi, initial, p.title);
            }
        }
        for (auto& p : inputParts)
            configInput(p.id, p.title);
        for (auto& p : outputParts)
            configOutput(p.id, p.title);
        for (auto& p : lampParts)
            configLight(p.id, p.title);
    }

    // Reuse only identical inputs. Automation and audio-rate modulation
    // are still sampled every frame, including immediately after reset.
    template<float (*convert)(float)>
    struct CachedControl {
        float argument = 0.f, result = convert(0.f);
        float operator()(float x) {
            if (x != argument) {
                result = convert(x);
                argument = x;
            }
            return result;
        }
    };
    CachedControl<std::exp2> pitchCV, master, range1, range2, mgRate;
    CachedControl<ms20::taper> controls[NUM_PARAMS];

    ms20::Voice voice;
    dsp::Decimator<ms20::Voice::factor, 12> decimator;
    dsp::SchmittTrigger gate, secondGate, firstGate, clock;
    dsp::ClockDivider lightClock;

    void onReset(const ResetEvent& e) override {
        Module::onReset(e);
        voice = {};
        decimator.reset();
        gate.reset();
        secondGate.reset();
        firstGate.reset();
        clock.reset();
    }

    float input(int id, float normal=0.f) {
        float x = inputs[id].getNormalVoltage(normal);
        return std::isfinite(x) ? std::clamp(x, -20.f, 20.f) : 0.f;
    }

    void process(const ProcessArgs& args) override {
        using namespace ms20;
        auto p = [&](int id) { return params[id].getValue(); };
        auto knob = [&](int id) { return p(id)*.1f; };
        auto tapered = [&](int id) { return controls[id](knob(id)); };
        auto send = [&](int id, float x) { outputs[id].setVoltage(std::clamp(x, -12.f, 12.f)); };
        float dt = args.sampleTime;
        auto& v = voice;
        v.sources(dt, mgRate(12.f*knob(MG_RATE_PARAM)), knob(MG_WAVE_PARAM));
        send(MG_SHAPED_OUTPUT, v.triangle);
        send(MG_PULSE_OUTPUT, v.pulse);
        send(WHITE_OUTPUT, v.white);
        send(PINK_OUTPUT, v.pink);

        bool button = p(TRIG_SW_PARAM) > .5f;
        gate.process(input(TRIG_INPUT));
        secondGate.process(input(TRIG_ALT_INPUT));
        bool key = button || gate.isHigh() || secondGate.isHigh();
        firstGate.process(input(EG1_TRIG_INPUT, key ? 10.f : 0.f));
        v.eg.step(dt, firstGate.isHigh(), key,
                  tapered(EG1_DELAY_PARAM), tapered(EG1_ATTACK_PARAM), tapered(EG1_RELEASE_PARAM),
                  tapered(EG2_HOLD_PARAM), tapered(EG2_ATTACK_PARAM), tapered(EG2_DECAY_PARAM),
                  knob(EG2_SUSTAIN_PARAM), tapered(EG2_RELEASE_PARAM));
        send(EG1_OUTPUT, v.eg.first);
        send(EG1_REV_OUTPUT, 5.f-v.eg.first);
        send(EG2_OUTPUT, v.eg.second);
        send(EG2_REV_OUTPUT, 5.f-v.eg.second);
        send(TRIG_OUTPUT, key ? 10.f : 0.f);
        send(TRIG_SW_OUTPUT, button ? 10.f : 0.f);

        if (clock.process(input(SH_CLOCK_INPUT, v.pulse)))
            v.held = input(SH_INPUT, v.white);
        send(SH_OUTPUT, v.held);
        send(VCA_OUTPUT, input(VCA_INPUT)*unit(input(CONTROL_INPUT)/5.f));
        auto& esp = v.esp;
        esp.step(input(ESP_INPUT), dt, tapered(ESP_SIGNAL_LEVEL_PARAM), knob(ESP_LOW_CUT_FREQ_PARAM),
                 knob(ESP_HIGH_CUT_FREQ_PARAM), knob(ESP_THRESHOLD_LEVEL_PARAM));
        send(ESP_AMP_OUTPUT, esp.amp);
        send(ESP_FILTER_OUTPUT, esp.band);
        send(ESP_ENV_OUTPUT, esp.env);
        send(ESP_TRIG_OUTPUT, esp.gate ? 10.f : 0.f);
        send(ESP_CV_OUTPUT, esp.hz/130.8128f * (2.f*knob(ESP_CV_ADJUST_PARAM)));

        float target = inputs[HZ_V_INPUT].isConnected() ?
            std::max(.001f, input(HZ_V_INPUT)) : 2.f*pitchCV(std::clamp(input(V_OCT_INPUT), -10.f, 6.f));
        if (v.pitch == 0)
            v.pitch = target;
        v.pitch = approach(v.pitch, target, dt, .44f*tapered(PORTAMENTO_PARAM));
        send(CV_OUTPUT, v.pitch);
        float total = input(TOTAL_INPUT, v.triangle);
        auto mod = [&](int mg, int env, int jack, float normal) {
            return total*tapered(mg) + input(jack, normal)*tapered(env);
        };
        float tune = p(MASTER_TUNE_PARAM)/60.f +
                     mod(VCO_MG_PARAM, VCO_EG1_PARAM, FREQ_INPUT, v.eg.first);
        float base = v.pitch * 130.8128f * master(std::clamp(tune, -10.f, 10.f));
        float f1 = base * range1(p(VCO1_SCALE_PARAM)-2.f);
        float f2 = base * range2(p(VCO2_SCALE_PARAM)-1.f+p(VCO2_PITCH_PARAM)/5.f);
        bool late = p(FILTER_TYPE_PARAM) > .5f;
        if (late != v.lp.late) {
            decimator.reset();
            v.output = {};
            v.dc = 0;
        }
        if (late)
            v.output.control(v.eg.second, input(GAIN_INPUT));
        auto tuneFilter = [&](ms20::Filter& f, int cut, int peak, int mg, int eg, int jack) {
            float rate = args.sampleRate*Voice::factor;
            if (late)
                f.tuneOta(rate, knob(cut), knob(peak), total, tapered(mg),
                          input(jack, v.eg.second), tapered(eg));
            else
                f.tune(rate, knob(cut), knob(peak), mod(mg, eg, jack, v.eg.second));
        };
        tuneFilter(v.hp, HPF_CUTOFF_PARAM, HPF_PEAK_PARAM, HPF_MG_PARAM, HPF_EG2_PARAM, HPF_INPUT);
        tuneFilter(v.lp, LPF_CUTOFF_PARAM, LPF_PEAK_PARAM, LPF_MG_PARAM, LPF_EG2_PARAM, LPF_INPUT);
        float samples[Voice::factor];
        float width = std::clamp(knob(VCO1_PW_PARAM)+input(PWM_INPUT)*.1f, .015f, .985f);
        v.render(samples, args.sampleRate, f1, f2, int(p(VCO1_WAVE_PARAM)), int(p(VCO2_WAVE_PARAM)),
                 width, tapered(VCO1_LEVEL_PARAM), tapered(VCO2_LEVEL_PARAM),
                 p(SYNC_PARAM)>.5f, p(FM_PARAM)>.5f, input(EXT_SIGNAL_INPUT));
        float audio = decimator.process(samples);
        if (late) {
            float wiper = audio*knob(VOLUME_PARAM);
            send(PHONES_OUTPUT, wiper);
            send(SIGNAL_OUTPUT, wiper);
        }
        else {
            v.dc = approach(v.dc, audio, dt, .02f);
            float gain = gainCurve(v.eg.second + input(GAIN_INPUT));
            float pre = 6.f*std::tanh(1.5f*(v.dc-audio)*gain);
            send(PHONES_OUTPUT, pre);
            send(SIGNAL_OUTPUT, pre*tapered(VOLUME_PARAM));
        }

        if (lightClock.process()) {
            lights[POWER_LIGHT].setBrightness(p(VOLUME_PARAM)>0);
            lights[MG_LIGHT].setBrightness(v.pulse*.2f);
            lights[EG_LIGHT].setBrightness(v.eg.second*.2f);
            lights[PEAK_LIGHT].setBrightness(esp.env>4.f);
            lights[TRIGGER_LIGHT].setBrightness(esp.gate);
        }
    }
};

struct KitWidget : ModuleWidget {
    KitWidget(Kit* module) {
        setModule(module);
        setPanel(artwork("MS20"));
        for (auto& p : paramParts) {
            app::ParamWidget* widget;
            if (p.arc) {
                auto* knob = new app::SvgKnob;
                knob->setSvg(artwork(p.kind));
                knob->shadow->opacity = 0.f;
                knob->maxAngle = p.arc * M_PI / 180.f;
                knob->minAngle = -knob->maxAngle;
                knob->snap = *p.choices != '\0';
                knob->smooth = !knob->snap;
                widget = knob;
            }
            else {
                auto* sw = new app::SvgSwitch;
                sw->addFrame(artwork(std::string(p.kind) + "0"));
                sw->addFrame(artwork(std::string(p.kind) + "1"));
                sw->momentary = p.id == TRIG_SW_PARAM;
                sw->shadow->opacity = 0.f;
                widget = sw;
            }
            widget->module = module;
            widget->paramId = p.id;
            widget->initParamQuantity();
            widget->box.pos = p.center().minus(widget->box.size.div(2));
            addParam(widget);
        }
        for (auto& p : inputParts) {
            auto* port = createInput<app::SvgPort>({}, module, p.id);
            port->setSvg(artwork("Socket"));
            port->shadow->opacity = 0.f;
            port->box.pos = p.center().minus(port->box.size.div(2));
            addInput(port);
        }
        for (auto& p : outputParts) {
            auto* port = createOutput<app::SvgPort>({}, module, p.id);
            port->setSvg(artwork("Output"));
            port->shadow->opacity = 0.f;
            port->box.pos = p.center().minus(port->box.size.div(2));
            addOutput(port);
        }
        for (auto& p : lampParts) {
            addChild(createLightCentered<SmallLight<RedLight>>(p.center(), module, p.id));
        }
    }
};
} // namespace

Model* modelMS20 = createModel<Kit, KitWidget>("MS20");
