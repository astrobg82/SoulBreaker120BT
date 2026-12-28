#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_dsp/juce_dsp.h>
#include "BinaryData.h"
using namespace juce;
using APVTS = AudioProcessorValueTreeState;

const StringArray preNames{"12AX7 / ECC83", "7025", "12AT7 / ECC81", "12AU7 / ECC82", "12AY7", "5751", "EF86"};
const StringArray powerNames{"6L6GC", "5881", "EL34", "6V6", "KT88", "6550"};
struct Pre { float gain, mid, tone; };     // drive, mid dB, top dB
const Pre pres[] = {{1,0,0},{1,0,-1},{.65f,0,2},{.25f,-1,-1},{.45f,0,-2},{.75f,0,-3},{1.15f,4,0}};
struct Power { float head, mid, low, top; };
const Power powers[] = {{1,-2,2,2},{.85f,1,1,0},{.8f,4,0,2},{.6f,2,-2,-1},{1.4f,0,3,0},{1.3f,-1,1,3}};

static APVTS::ParameterLayout layout() {
    APVTS::ParameterLayout l;
    auto f = [&](const char* id, float def) { l.add(std::make_unique<AudioParameterFloat>(ParameterID{id, 1}, id, 0.0f, 1.0f, def)); };
    auto b = [&](const char* id, bool def) { l.add(std::make_unique<AudioParameterBool>(ParameterID{id, 1}, id, def)); };
    for (auto id : {"cGain", "cBass", "cLo", "cHi", "cLevel", "cPres", "cDepth"}) f(id, 0.5f);
    for (auto id : {"lGain", "lBass", "lLo", "lHi", "lLevel", "lPres", "lDepth"}) f(id, 0.5f);
    f("lTight", 0.4f); f("output", 0.4f); f("mix", 1.0f); f("gate", 0.15f); f("bias", 0.5f);
    b("lead", false); b("standby", true); b("power", true); b("bright", false); b("v115", false);
    b("cab", true); b("loop", false); b("line", false); b("midi", true);
    l.add(std::make_unique<AudioParameterChoice>(ParameterID{"pre", 1}, "Preamp tube", preNames, 0));
    l.add(std::make_unique<AudioParameterChoice>(ParameterID{"pow", 1}, "Power tube", powerNames, 0));
    l.add(std::make_unique<AudioParameterChoice>(ParameterID{"ohms", 1}, "Speaker", StringArray{"4", "8", "16"}, 1));
    return l;
}

class Amp : public AudioProcessor {
public:
    APVTS apvts{*this, nullptr, "state", layout()};
    std::atomic<float> meter{0};
    Amp() : AudioProcessor(BusesProperties().withInput("In", AudioChannelSet::stereo(), true)
                                            .withOutput("Out", AudioChannelSet::stereo(), true)) {}
    void prepareToPlay(double rate, int block) override {
        sr = rate; maxBlock = block;
        os.initProcessing((size_t) block); os.reset();
        setLatencySamples((int) os.getLatencyInSamples());
        for (auto& f : eq) { *f.coefficients = dsp::IIR::ArrayCoefficients<float>::makeAllPass(sr, 1000.0f); f.reset(); }
        echo.assign((size_t) (rate * 0.35), 0.0f); echoPos = 0;
        env = hp1 = hp2 = 0; gateGain = 1;
    }
    void releaseResources() override {}
    bool isBusesLayoutSupported(const BusesLayout& l) const override {
        return l.getMainOutputChannelSet() == AudioChannelSet::stereo()
            && (l.getMainInputChannelSet() == AudioChannelSet::mono() || l.getMainInputChannelSet() == AudioChannelSet::stereo());
    }
    float get(const String& id) const { return apvts.getRawParameterValue(id)->load(); }
    void toggle(const String& id) { auto* p = apvts.getParameter(id); p->setValueNotifyingHost(p->getValue() > 0.5f ? 0.0f : 1.0f); }

    void processBlock(AudioBuffer<float>& buf, MidiBuffer& midi) override {
        ScopedNoDenormals noDenormals;
        for (const auto m : midi) {
            const auto msg = m.getMessage();
            if (get("midi") > 0.5f && msg.isController() && msg.getControllerNumber() == 64) {
                auto* p = apvts.getParameter("lead"); p->setValueNotifyingHost(msg.getControllerValue() >= 64 ? 1.0f : 0.0f);
            }
        }
        const int n = buf.getNumSamples();
        if (n > maxBlock || n == 0) { buf.clear(); return; }
        const bool lead = get("lead") > 0.5f, live = get("power") > 0.5f && get("standby") > 0.5f;
        const String c = lead ? "l" : "c";
        const auto& pre = pres[(int) get("pre")];
        const auto& pw = powers[(int) get("pow")];
        auto* x = buf.getWritePointer(0);
        if (getTotalNumInputChannels() > 1) { buf.addFrom(0, 0, buf, 1, 0, n); buf.applyGain(0, 0, n, 0.5f); }

        const float thresh = get("gate") * get("gate") * 0.08f, release = std::exp(-1.0f / (float) (sr * 0.08));
        float peak = 0;
        for (int i = 0; i < n; ++i) {
            const float a = std::abs(x[i]);
            peak = jmax(peak, a);
            env = jmax(a, env * release);
            gateGain += 0.002f * ((env >= thresh ? 1.0f : 0.0f) - gateGain);
            x[i] *= gateGain;
        }
        meter.store(get("power") > 0.5f ? peak : 0.0f);
        const float mix = get("mix");

        // Preamp at 4x sample rate.
        float* chans[] = {x};
        dsp::AudioBlock<float> block(chans, 1, (size_t) n);
        auto up = os.processSamplesUp(block);
        const float g = get(c + "Gain"), drive = pre.gain * (lead ? 8.0f + g * g * 90.0f : 0.8f + g * g * 9.0f);
        const float k = 1.0f - std::exp(-MathConstants<float>::twoPi * (lead ? 80.0f + get("lTight") * 320.0f : 30.0f) / (float) (sr * 4));
        auto* y = up.getChannelPointer(0);
        for (size_t i = 0; i < up.getNumSamples(); ++i) {
            const float clean = y[i];
            float s = std::tanh(clean * drive + 0.15f) - 0.149f;
            if (lead) {
                hp1 += k * (s - hp1); s = std::tanh((s - hp1) * 4.0f);
                hp2 += k * (s - hp2); s = std::tanh((s - hp2) * 2.0f);
            }
            y[i] = s * (lead ? 0.45f : 0.7f) * mix + clean * (1 - mix);
        }
        os.processSamplesDown(block);

        using C = dsp::IIR::ArrayCoefficients<float>;
        auto dB = [](float v) { return Decibels::decibelsToGain(v); };
        auto knob = [&](const char* id) { return (get(c + id) - 0.5f) * 24.0f; };
        const float ohms = get("ohms") - 1.0f;
        *eq[0].coefficients = C::makeLowShelf(sr, 120.0f, 0.7f, dB(knob("Bass") + pw.low));
        *eq[1].coefficients = C::makePeakFilter(sr, 420.0f, 0.8f, dB(knob("Lo") + pre.mid * 0.5f));
        *eq[2].coefficients = C::makePeakFilter(sr, 1500.0f, 0.8f, dB(knob("Hi") + pw.mid + pre.mid * 0.5f));
        *eq[3].coefficients = C::makeHighShelf(sr, 3800.0f, 0.7f, dB(knob("Pres") + pw.top + pre.tone + (get("bright") > 0.5f ? 5.0f : 0.0f)));
        *eq[4].coefficients = C::makePeakFilter(sr, 85.0f, 1.0f, dB(knob("Depth") - ohms * 1.5f));
        *eq[5].coefficients = C::makeHighPass(sr, 75.0f);
        *eq[6].coefficients = C::makeLowPass(sr, 5000.0f - ohms * 500.0f);
        *eq[7].coefficients = C::makeLowPass(sr, 6500.0f);

        const float head = pw.head * (get("v115") > 0.5f ? 0.85f : 1.0f), bias = (get("bias") - 0.5f) * 0.6f;
        const float level = get(c + "Level"), out = get("output");
        const float vol = level * level * out * out * 6.0f * (get("line") > 0.5f ? 0.5f : 1.0f);
        const bool cab = get("cab") > 0.5f, loop = get("loop") > 0.5f;
        for (int i = 0; i < n; ++i) {
            float s = x[i];
            for (int f = 0; f < 5; ++f) s = eq[f].processSample(s);
            const float d = echo[(size_t) echoPos];
            echo[(size_t) echoPos] = s + d * 0.35f;
            echoPos = (echoPos + 1) % (int) echo.size();
            if (loop) s += d * 0.35f;
            s = head * (std::tanh(s / head + bias) - std::tanh(bias));
            const float speaker = eq[7].processSample(eq[6].processSample(eq[5].processSample(s)));
            x[i] = live ? jlimit(-1.0f, 1.0f, (cab ? speaker : s) * vol) : 0.0f;
        }
        buf.copyFrom(1, 0, buf, 0, 0, n);
    }
    AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }
    const String getName() const override { return "Soulbreaker SB-120"; }
    bool acceptsMidi() const override { return true; }
    bool producesMidi() const override { return false; }
    double getTailLengthSeconds() const override { return 1.0; }
    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram(int) override {}
    const String getProgramName(int) override { return {}; }
    void changeProgramName(int, const String&) override {}
    void getStateInformation(MemoryBlock& m) override { if (auto x = apvts.copyState().createXml()) copyXmlToBinary(*x, m); }
    void setStateInformation(const void* d, int size) override { if (auto x = getXmlFromBinary(d, size)) apvts.replaceState(ValueTree::fromXml(*x)); }
private:
    double sr = 44100;
    dsp::Oversampling<float> os{1, 2, dsp::Oversampling<float>::filterHalfBandPolyphaseIIR};
    int maxBlock = 0;
    dsp::IIR::Filter<float> eq[8];
    std::vector<float> echo;
    int echoPos = 0;
    float env = 0, hp1 = 0, hp2 = 0, gateGain = 1;
};

struct Look : LookAndFeel_V4 {
    void drawRotarySlider(Graphics& g, int x, int y, int w, int h, float pos, float a0, float a1, Slider&) override {
        const Point<float> c((float) x + (float) w * 0.5f, (float) y + (float) h * 0.5f);
        const float R = (float) jmin(w, h) * 0.5f, r = R - 11, a = a0 + pos * (a1 - a0);
        g.setColour(Colour(0xffdddddd));
        for (int i = 0; i < 11; ++i) {
            const float t = a0 + (a1 - a0) * (float) i / 10;
            g.drawLine({c.getPointOnCircumference(R - 7, t), c.getPointOnCircumference(R - 1, t)}, 1.6f);
        }
        auto disc = [&](float rad, Point<float> at) { return Rectangle<float>(rad * 2, rad * 2).withCentre(at); };
        g.setColour(Colours::black.withAlpha(0.55f)); g.fillEllipse(disc(r, c.translated(3, 7)));
        g.setGradientFill(ColourGradient(Colour(0xff55555a), c.x - r, c.y - r, Colour(0xff050506), c.x + r * 0.5f, c.y + r * 0.5f, false));
        g.fillEllipse(disc(r, c));
        ColourGradient cap(Colour(0xfff0f0f2), c.x - r, c.y - r, Colour(0xff5c5c62), c.x + r, c.y + r, false);
        cap.addColour(0.5, Colour(0xffb4b4ba));
        g.setGradientFill(cap); g.fillEllipse(disc(r * 0.72f, c));
        g.setColour(Colours::white); g.drawLine({c.getPointOnCircumference(r * 0.28f, a), c.getPointOnCircumference(r * 0.94f, a)}, 4.0f);
    }
};

// Lever switch: slides between down (off) and up (on).
struct Lever : Component, SettableTooltipClient {
    Amp& amp; String id; float pos = 0;
    Lever(Amp& a, String i) : amp(a), id(i) { pos = amp.get(id); setTitle(id); }
    void step() { const float t = amp.get(id); if (std::abs(t - pos) > 0.001f) { pos += (t - pos) * 0.45f; repaint(); } }
    void paint(Graphics& g) override {
        const Point<float> c((float) getWidth() / 2, (float) getHeight() / 2);
        const Point<float> tip(c.x, c.y + 28 - 56 * pos);
        g.setColour(Colour(0xffc4c4ca)); g.fillEllipse(Rectangle<float>(34, 34).withCentre(c));
        g.setColour(Colour(0xff2a2a2e)); g.fillEllipse(Rectangle<float>(18, 18).withCentre(c));
        g.setColour(Colour(0xff8c8c92)); g.drawLine({c, tip}, 11);
        g.setGradientFill(ColourGradient(Colours::white, tip.x - 6, tip.y - 6, Colour(0xff66666c), tip.x + 9, tip.y + 9, true));
        g.fillEllipse(Rectangle<float>(19, 19).withCentre(tip));
    }
    void mouseDown(const MouseEvent&) override { amp.toggle(id); }
};

struct Hot : Component {   // invisible clickable area with an optional indicator lamp
    std::function<void()> click; std::function<bool()> lit;
    Hot() { setMouseCursor(MouseCursor::PointingHandCursor); }
    void paint(Graphics& g) override { if (lit && lit()) { g.setColour(Colour(0xffff9a1f)); g.fillEllipse((float) getWidth() / 2 - 5, 0, 10, 10); } }
    void mouseDown(const MouseEvent&) override { if (click) click(); repaint(); }
};

struct Face : Component, private Timer {
    Amp& amp;
    bool rear = false;
    float glow = 0;
    Image front = ImageCache::getFromMemory(BinaryData::front_jpg, BinaryData::front_jpgSize);
    Image back = ImageCache::getFromMemory(BinaryData::back_jpg, BinaryData::back_jpgSize);
    Image tube = ImageCache::getFromMemory(BinaryData::tube_png, BinaryData::tube_pngSize);
    Image mesh = ImageCache::getFromMemory(BinaryData::mesh_png, BinaryData::mesh_pngSize);
    struct Knob { std::unique_ptr<Slider> s; std::unique_ptr<APVTS::SliderAttachment> a; bool rear; int channel; };
    std::vector<Knob> knobs;
    std::vector<std::pair<std::unique_ptr<Lever>, bool>> levers;
    std::vector<std::pair<std::unique_ptr<Hot>, int>> hots;   // page: 0 front, 1 rear

    Face(Amp& p) : amp(p) {
        const char* ids[] = {"cGain", "cBass", "cLo", "cHi", "lGain", "lBass", "lLo", "lHi", "lTight", "lLevel"};
        const int xs[] = {437, 562, 688, 814, 1012, 1139, 1266, 1393, 1520, 1647};
        for (int i = 0; i < 10; ++i) knob(ids[i], xs[i], 632, 126, false);
        knob("cPres", 1844, 632, 126, false, 0); knob("lPres", 1844, 632, 126, false, 1);
        knob("cDepth", 1969, 632, 126, false, 0); knob("lDepth", 1969, 632, 126, false, 1);
        knob("output", 2094, 632, 126, false);
        knob("mix", 1563, 630, 130, true); knob("gate", 1293, 250, 110, true); knob("bias", 2355, 630, 60, true);
        lever("bright", 267, 626, false); lever("lead", 2263, 626, false); lever("standby", 2347, 626, false);
        lever("power", 2436, 626, false); lever("v115", 440, 626, true); lever("cab", 1293, 398, true);
        const int ohmX[] = {697, 860, 1022};
        for (int i = 0; i < 3; ++i)
            hot(1, {ohmX[i] - 34, 575, 68, 100}, [this, i] { auto* q = amp.apvts.getParameter("ohms"); q->setValueNotifyingHost((float) i / 2); },
                [this, i] { return (int) amp.get("ohms") == i; });
        for (int jx : {1272, 1408}) hot(1, {jx - 34, 575, 68, 100}, [this] { amp.toggle("loop"); }, [this] { return amp.get("loop") > 0.5f; });
        hot(1, {1773, 575, 68, 100}, [this] { amp.toggle("line"); }, [this] { return amp.get("line") > 0.5f; });
        hot(1, {1949, 575, 68, 100}, [this] { amp.toggle("lead"); }, [this] { return amp.get("lead") > 0.5f; });
        hot(1, {2134, 575, 76, 100}, [this] { amp.toggle("midi"); }, [this] { return amp.get("midi") > 0.5f; });
        hot(1, {150, 203, 1042, 259}, [this] { menu("pre", preNames); });
        hot(1, {1395, 203, 1042, 259}, [this] { menu("pow", powerNames); });
        hot(0, {1238, 750, 100, 55}, [this] { flip(); });
        hot(1, {1238, 750, 100, 55}, [this] { flip(); });
        show(); setSize(2576, 888); startTimerHz(30);
    }
    void knob(const char* id, int x, int y, int size, bool onRear, int channel = -1) {
        Knob k{std::make_unique<Slider>(Slider::RotaryHorizontalVerticalDrag, Slider::NoTextBox), nullptr, onRear, channel};
        k.s->setTitle(id); k.s->setPopupDisplayEnabled(true, false, this);
        addChildComponent(*k.s); k.s->setBounds(x - size / 2, y - size / 2, size, size);
        k.a = std::make_unique<APVTS::SliderAttachment>(amp.apvts, id, *k.s);
        k.s->textFromValueFunction = [](double v) { return String(v * 10.0, 1); };
        k.s->setDoubleClickReturnValue(true, amp.apvts.getParameter(id)->getDefaultValue());
        knobs.push_back(std::move(k));
    }
    void lever(const char* id, int x, int y, bool onRear) {
        auto l = std::make_unique<Lever>(amp, id);
        addChildComponent(*l); l->setBounds(x - 24, y - 42, 48, 84);
        levers.emplace_back(std::move(l), onRear);
    }
    void hot(int page, Rectangle<int> r, std::function<void()> click, std::function<bool()> lit = {}) {
        auto h = std::make_unique<Hot>();
        h->click = std::move(click); h->lit = std::move(lit);
        addChildComponent(*h); h->setBounds(r);
        hots.emplace_back(std::move(h), page);
    }
    void show() {
        const int channel = amp.get("lead") > 0.5f ? 1 : 0;
        for (auto& k : knobs) k.s->setVisible(k.rear == rear && (k.channel < 0 || k.channel == channel));
        for (auto& l : levers) l.first->setVisible(l.second == rear);
        for (auto& h : hots) h.first->setVisible(h.second == (rear ? 1 : 0));
    }
    void flip() { rear = !rear; show(); repaint(); }
    void menu(const String& id, const StringArray& names) {
        PopupMenu m;
        for (int i = 0; i < names.size(); ++i) m.addItem(i + 1, names[i], true, (int) amp.get(id) == i);
        m.showMenuAsync(PopupMenu::Options(), [safe = Component::SafePointer<Face>(this), id](int r) {
            if (safe == nullptr || r == 0) return;
            auto* p = safe->amp.apvts.getParameter(id);
            p->setValueNotifyingHost(p->convertTo0to1((float) (r - 1)));
            safe->repaint();
        });
    }
    void timerCallback() override {
        const float target = jlimit(0.0f, 1.0f, std::sqrt(amp.meter.exchange(0.0f)) * 1.6f);
        glow = target > glow ? target : glow * 0.85f;
        show();
        for (auto& l : levers) l.first->step();
        for (auto& h : hots) h.first->repaint();
        repaint();
    }
    // The valves are part of the panel picture: add glow with signal, darken with power off.
    void valve(Graphics& g, float x, float top, float bottom, float w) {
        if (amp.get("power") < 0.5f) {
            g.setColour(Colours::black.withAlpha(0.65f)); g.fillEllipse(x - w / 2, top, w, bottom - top);
        } else if (glow > 0.01f) {
            const float cy = bottom - (bottom - top) * 0.3f;
            g.setGradientFill(ColourGradient(Colour(0xffffa21f).withAlpha(glow * 0.8f), x, cy, Colours::transparentBlack, x + w, cy, true));
            g.fillEllipse(x - w, cy - w, w * 2, w * 2);
        }
    }
    void paint(Graphics& g) override {
        g.drawImage(rear ? back : front, getLocalBounds().toFloat());
        g.setColour(Colours::white); g.setFont(FontOptions(18.0f, Font::bold));
        if (rear) {
            g.drawText(preNames[(int) amp.get("pre")], 150, 462, 1042, 18, Justification::centred);
            g.drawText(powerNames[(int) amp.get("pow")], 1395, 462, 1042, 18, Justification::centred);
            for (float x : {470.0f, 671.0f, 873.0f}) valve(g, x, 270, 440, 100);
            for (float x : {1672.0f, 1915.0f, 2156.0f}) valve(g, x, 215, 440, 130);
        } else {
            for (float x : {525.0f, 747.0f, 970.0f, 1192.0f}) valve(g, x, 240, 418, 100);
            for (float x : {1580.0f, 1830.0f, 2078.0f, 2308.0f}) valve(g, x, 178, 418, 130);
            if (amp.get("lead") < 0.5f) { g.setColour(Colour(0xff3a2a18)); g.fillEllipse(2251, 533, 24, 24); }
            if (amp.get("power") < 0.5f) { g.setColour(Colour(0xff3a1216)); g.fillEllipse(2424, 533, 24, 24); }
        }
    }
};

struct Editor : AudioProcessorEditor {
    Look look; Face face;
    Editor(Amp& p) : AudioProcessorEditor(p), face(p) {
        setLookAndFeel(&look); addAndMakeVisible(face);
        setResizable(true, true); setResizeLimits(1030, 354, 2576, 886);
        getConstrainer()->setFixedAspectRatio(2576.0 / 888.0);
        setSize(1288, 444);
    }
    ~Editor() override { setLookAndFeel(nullptr); }
    void resized() override { face.setTransform(AffineTransform::scale((float) getWidth() / 2576.0f)); }
};
AudioProcessorEditor* Amp::createEditor() { return new Editor(*this); }
AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new Amp(); }
