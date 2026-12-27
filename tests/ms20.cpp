#include <engine/Engine.hpp>
#undef PRIVATE
#include "../src/MS20/MS20.cpp"
#include <cassert>
#include <iostream>
#include <fstream>

Plugin* pluginInstance = nullptr;

static void mathTests() {
    // Compare to double libm rounded to float, allowing one adjacent float.
    auto check = [](float actual, float reference) {
        assert(std::isfinite(actual));
        assert(actual == reference || actual == std::nextafter(reference, actual));
    };
    for (int i=0; i<=262144; ++i) {
        float f = float(i)/262144;
        float x = 160*f-80;
        check(ms20::dspMath.exp(x), float(std::exp(double(x))));
        float y = std::exp2(64*f-24);
        check(ms20::dspMath.log(y), float(std::log(double(y))));
        float z = 20*f-10;
        check(ms20::otaTransfer(z), float(std::tanh(double(z))));
        float w = .111f*3.14159265f*f;
        check(ms20::dspMath.warp(w), float(std::tan(double(w))));
    }
    for (float x : {std::nextafter(1.f,0.f), 1.f, std::nextafter(1.f,2.f)})
        check(ms20::dspMath.log(x), float(std::log(double(x))));
    assert(std::isnan(ms20::dspMath.log(-1.f)));
    assert(std::isnan(ms20::otaTransfer(NAN)));
}

static void filterTests(const std::string& root) {
    constexpr int rate = 192000;
    for (bool high : {false, true}) {
        std::ifstream data(root + "/doc/MS-20/filter_drive.csv");
        std::string line;
        std::getline(data, line);
        for (float peak : {0.f, .5f, 1.f}) {
            for (float amplitude : {.05f, .5f, 2.5f}) {
                ms20::Filter f;
                f.tune(rate, .5f, peak, 0);
                float lo = 10, hi = -10;
                for (int i=0; i<rate/10; ++i) {
                    float x = amplitude*std::sin(2*M_PI*500*i/rate);
                    float y = high ? f.highpass(x) : f.lowpass(x);
                    if (i >= rate*6/100) {
                        lo = std::min(lo, y);
                        hi = std::max(hi, y);
                    }
                }
                std::cout << (high ? "HP" : "LP") << " peak " << peak
                          << " drive " << amplitude << " Vpp " << hi-lo << std::endl;
                assert(std::getline(data, line));
                std::replace(line.begin(), line.end(), ',', ' ');
                std::istringstream row(line);
                float cut, res, depth, cv, drive, hp, rms, lp;
                assert(row >> cut >> res >> depth >> cv >> drive >> hp >> rms >> lp);
                assert(cut==.5f && peak==res && drive==amplitude);
                float reference = high ? hp : lp;
                assert(std::abs((hi-lo)/reference-1) < .10f);
            }
        }

        ms20::Filter f;
        f.tune(rate, .5f, 1, 0);
        int first = -1, last = -1, edges = 0;
        float old = 0;
        for (int i=0; i<rate/2; ++i) {
            float y = high ? f.highpass(0) : f.lowpass(0);
            if (i > rate/4 && y >= 0 && old < 0) {
                if (first < 0)
                    first = i;
                last = i;
                ++edges;
            }
            old = y;
        }
        float hz = float(rate)*(edges-1)/(last-first);
        std::cout << "Free oscillation " << hz << " Hz" << std::endl;
        assert(edges>100 && std::abs(hz-500)<10);
    }
}

static void hybridTests() {
    // HP -> LP series rows from doc/MS-20/harmonics.csv, before VCA.
    constexpr int rate = 192000;
    for (auto ref : {std::array<double, 3>{.5, -19.73, -20.76},
                     {2.5, -20.23, -17.90}, {5., -20.84, -17.28}}) {
        ms20::Filter h, l;
        h.tune(rate, .5f, .5f, 0);
        l.tune(rate, .5f, .5f, 0);
        double re[3]{}, im[3]{};
        for (int i=0; i<1040*192; ++i) {
            double phase = 2*M_PI*500*i/rate;
            float y = l.lowpass(h.highpass(ref[0]*std::sin(phase)));
            if (i < 960*192)
                continue;
            for (int n=0; n<3; ++n) {
                re[n] += y*std::cos((n+1)*phase);
                im[n] += y*std::sin((n+1)*phase);
            }
        }
        for (int n=1; n<3; ++n) {
            double dbc = 20*std::log10(std::hypot(re[n],im[n])/std::hypot(re[0],im[0]));
            assert(std::abs(dbc-ref[n]) < 1.);
        }
    }
    // Bracket onset and check full-PEAK swing across the calibrated range.
    for (bool hp : {false,true}) {
        for (float cut : {.35f,.5f,.65f}) {
            for (float peak : {.71f,.74f,1.f}) {
                ms20::Filter f;
                f.tune(rate, cut, peak, 0);
                float lo = 10, hi = -10;
                for (int i=0; i<rate; ++i) {
                    float x = i<30 ? .002f : 0.f;
                    float y = hp ? f.highpass(x) : f.lowpass(x);
                    if (i>rate*9/10) {
                        lo = std::min(lo,y);
                        hi = std::max(hi,y);
                    }
                }
                if (peak==1.f)
                    assert(std::abs(hi-lo-.5f)<.01f);
                else if (peak<.72f)
                    assert(hi-lo<.001f);
                else
                    assert(hi-lo>.01f);
            }
        }
    }
}

static void otaTests(const std::string& root) {
    std::ifstream data(root + "/doc/MS-20/rev2.csv");
    std::string line;
    assert(std::getline(data, line));
    int count = 0;
    while (std::getline(data, line)) {
        ++count;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        std::string mode;
        float hc, lc, peak, drive, depth, cv, ref[2], hz[2];
        assert(row >> mode >> hc >> lc >> peak >> drive >> depth >> cv
                   >> hz[0] >> hz[1] >> ref[0] >> ref[1]);
        for (int lp = 0; lp < 2; ++lp) {
            bool ac = mode == "ac", series = mode == "series";
            int rate = ac && hc == 1 ? 768000 : 192000;
            ms20::Filter h, l;
            h.tuneOta(rate, hc, peak, cv, ms20::taper(depth), 0, 0);
            l.tuneOta(rate, lc, peak, cv, ms20::taper(depth), 0, 0);
            float freq = hz[lp];
            float lo = 100, hi = -100, prev = 0;
            int first = -1, last = -1, edges = 0;
            int n = ac ? int(rate*std::max(.1f, 20/freq)) : rate*12/100;
            for (int i = 0; i < n; ++i) {
                float x = drive*std::sin(2*M_PI*freq*i/rate);
                if (mode == "free" && i >= rate/1000 && i < rate*14/10000)
                    x = .1f;
                float y = series || !lp ? h.highpass(x) : x;
                if (lp)
                    y = l.lowpass(y);
                if (i >= n*2/3) {
                    lo = std::min(lo, y);
                    hi = std::max(hi, y);
                    if (prev < 0 && y >= 0) {
                        if (!edges)
                            first = i;
                        last = i;
                        ++edges;
                    }
                }
                prev = y;
            }
            float measured = hi-lo;
            std::cout << mode << (lp ? " LP " : " HP ") << ref[lp] << " measured " << measured << std::endl;
            assert(std::abs(measured/ref[lp]-1) < .01f);
            if (mode == "free") {
                assert(edges >= 3);
                float actual = float(rate)*(edges-1)/(last-first);
                std::cout << "Free oscillation " << actual << " Hz" << std::endl;
                assert(std::abs(actual/hz[lp]-1) < .01f);
            }
        }
    }
    assert(count == 21);
}

static void vcaTests(const std::string& root) {
    std::ifstream file(root+"/doc/MS-20/vca_rev2.csv");
    std::string line;
    assert(std::getline(file, line));
    int count = 0;
    while (std::getline(file, line)) {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        float eg, init, drive, hz, volume, orange, r47, vpp, sine, cosine;
        assert(row >> eg >> init >> drive >> hz >> volume >> orange >> r47 >> vpp >> sine >> cosine);
        if (orange || r47 != 100000)
            continue;
        ++count;
        ms20::Rev2Vca v;
        v.control(eg, init);
        constexpr int rate = 192000;
        double re = 0, im = 0;
        float lo = 100, hi = -100;
        for (int i = 0; i < rate/10; ++i) {
            double angle = 2*M_PI*hz*i/rate;
            float out = v.step(drive*std::sin(angle), 1.f/rate)*volume;
            if (i >= rate/20 && i%4 == 0) {
                lo = std::min(lo, out);
                hi = std::max(hi, out);
                re += out*std::sin(angle)/1200;
                im += out*std::cos(angle)/1200;
            }
        }
        double error = std::hypot(re-sine, im-cosine);
        std::cout << "VCA " << eg << " " << init << " " << hz << " " << drive << " Vpp "
                  << hi-lo << " expected " << vpp << " complex error " << error << std::endl;
        assert(std::abs(hi-lo-vpp) < .02*vpp + .00001);
        assert(error < .01*vpp + .00001);
    }
    assert(count == 23);
}

static void chainTest(const std::string& root) {
    std::ifstream file(root+"/doc/MS-20/rev2_chain.csv");
    std::string line;
    assert(std::getline(file, line));
    constexpr int rate = 192000;
    ms20::Filter h, l;
    h.tuneOta(rate, .35f, .25f, 0, 0, 0, 0);
    l.tuneOta(rate, .65f, .60f, 0, 0, 0, 0);
    ms20::Rev2Vca v;
    int i = 0;
    while (std::getline(file, line)) {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        int start, stop;
        double reference;
        assert(row >> start >> stop >> reference);
        double sum = 0;
        for (; i < stop*192; ++i) {
            float ms = i/192.f;
            float eg = 5.f*ms20::unit(std::min((ms-10)/10, (90-ms)/30));
            if (i%4 == 0)
                v.control(eg, 0);
            float x = 2*std::sin(2*M_PI*500*i/rate);
            float y = .8f*v.step(l.lowpass(h.highpass(x)), 1.f/rate);
            if (i >= start*192 && i%4 == 0)
                sum += y*y;
        }
        double rms = std::sqrt(sum/((stop-start)*48));
        std::cout << start << " ms chain RMS " << rms << " expected " << reference << std::endl;
        assert(std::abs(rms-reference) < .01*reference + .0005);
    }
    assert(i == rate/5);
}

static void playback(int rate, bool late) {
    assert(ms20::gainCurve(0)==0.f && ms20::gainCurve(5)==1.f);
    assert(ms20::gainCurve(.5f)<.01f && ms20::gainCurve(2.5f)>.5f);
    std::unique_ptr<Module> m(modelMS20->createModule());
    Module::ProcessArgs args{float(rate), 1.f/rate, 0};
    auto plug = [&](int port, float value) {
        m->inputs[port].channels = 1;
        m->inputs[port].setVoltage(value);
    };
    auto tick = [&]() {
        m->process(args);
        ++args.frame;
        for (auto& o : m->outputs)
            assert(std::isfinite(o.getVoltage()) && std::abs(o.getVoltage()) <= 12.f);
        return m->outputs[SIGNAL_OUTPUT].getVoltage();
    };
    m->params[FILTER_TYPE_PARAM].setValue(late);
    float startup = tick();
    assert(late ? std::abs(startup) < 1e-6f : startup == 0);
    plug(TRIG_INPUT, 10);
    plug(SH_CLOCK_INPUT, 0);
    plug(SH_INPUT, -2);
    tick();
    plug(SH_CLOCK_INPUT, 10);
    tick();
    plug(SH_INPUT, 1);
    tick();
    assert(m->outputs[SH_OUTPUT].getVoltage()==-2);
    {
        for (int octave : {0,1}) {
            plug(V_OCT_INPUT, octave);
            double re = 0, im = 0;
            for (int i=0; i<rate/4; ++i) {
                float y = tick();
                if (late)
                    assert(y == m->outputs[PHONES_OUTPUT].getVoltage());
                double angle = 2*M_PI*(octave ? 523.251 : 261.626)*i/rate;
                re += y*std::cos(angle);
                im += y*std::sin(angle);
            }
            double amplitude = 8*std::hypot(re, im)/rate;
            std::cout << rate << " octave " << octave << " fundamental " << amplitude << std::endl;
            assert(amplitude > .1);
        }
    }
    plug(HZ_V_INPUT, 1.5f);
    plug(TRIG_INPUT, 0);
    for (int i=0; i<rate/10; ++i)
        tick();
    float residual = tick();
    std::cout << "release " << residual << std::endl;
    assert(std::abs(residual) < (late ? .015f : 1e-4f));
    assert(m->outputs[CV_OUTPUT].getVoltage()==1.5f);
    m->params[TRIG_SW_PARAM].setValue(1);
    tick();
    assert(m->outputs[TRIG_SW_OUTPUT].getVoltage()==10);
    plug(EG1_TRIG_INPUT, 0);
    for (int i=0; i<rate/20; ++i)
        tick();
    assert(m->outputs[EG1_OUTPUT].getVoltage()<.001f);
    assert(m->outputs[EG2_OUTPUT].getVoltage()>4.8f);
    m->params[ESP_CV_ADJUST_PARAM].setValue(5);
    m->params[ESP_HIGH_CUT_FREQ_PARAM].setValue(10);
    for (int i=0; i<rate/5; ++i) {
        plug(ESP_INPUT, std::sin(2*M_PI*440*i/rate));
        tick();
    }
    assert(std::abs(m->outputs[ESP_CV_OUTPUT].getVoltage()-440.f/130.8128f)<.15f);

    for (int i=0; i<rate; ++i) {
        if (i%113==0) {
            for (auto& part : paramParts)
                m->params[part.id].setValue((i/113+part.id)%3 ? part.hi : part.lo);
        }
        plug(TOTAL_INPUT, i%2 ? 12.f : -12.f);
        plug(EXT_SIGNAL_INPUT, i%31 ? 9.f : NAN);
        tick();
    }
}

int main(int argc, char** argv) {
    assert(argc==2);
    mathTests();
    filterTests(argv[1]);
    hybridTests();
    otaTests(argv[1]);
    vcaTests(argv[1]);
    chainTest(argv[1]);
    settings::headless = true;
    auto* ctx = new Context;
    contextSet(ctx);
    ctx->event = new widget::EventState;
    ctx->engine = new engine::Engine;
    {
        Plugin plugin;
        pluginInstance = &plugin;
        plugin.path = argv[1];
        plugin.slug = "Korgy";
        plugin.addModel(modelMS20);
        for (bool browser : {true, false}) {
            auto* m = browser ? nullptr : modelMS20->createModule();
            if (m)
                ctx->engine->addModule(m);
            std::unique_ptr<ModuleWidget> view(modelMS20->createModuleWidget(m));
            assert(view->box.size.x==72*app::RACK_GRID_WIDTH);
            assert(view->getParams().size()==40 && view->getInputs().size()==17 && view->getOutputs().size()==20);
            auto* panel = dynamic_cast<app::SvgPanel*>(view->getPanel());
            assert(panel && panel->svg);
            std::vector<Vec> centers;
            for (auto* shape = panel->svg->handle->shapes; shape; shape = shape->next) {
                if (!(shape->flags & NSVG_FLAGS_VISIBLE))
                    centers.emplace_back((shape->bounds[0]+shape->bounds[2])*.5f,
                                         (shape->bounds[1]+shape->bounds[3])*.5f);
            }
            assert(centers.size()==82);
            std::vector<math::Rect> areas;
            for (auto* knob : view->getParams())
                areas.push_back(knob->box);
            for (auto* port : view->getPorts())
                areas.push_back(port->box);
            for (auto& a : areas) {
                assert(a.size.x>0 && a.size.y>0 && view->box.contains(a));
                auto aligned = [&](Vec p) { return p.minus(a.getCenter()).norm()<.01f; };
                assert(std::count_if(centers.begin(), centers.end(), aligned)==1);
                for (auto& b : areas)
                    assert(&a==&b || !a.intersects(b));
            }
            for (auto* port : view->getPorts())
                port->module = nullptr; // No cable scene in this host.
        }
        for (int rate : {44100,48000,88200,96000,176400,192000})
            for (bool late : {false, true})
                playback(rate, late);
    }
    delete ctx->engine;
    delete ctx->event;
    contextSet(nullptr);
    ::operator delete(ctx);
    std::cout << "MS-20 tests passed\n";
}
