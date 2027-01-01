// Headless UI driver: instantiates the plugin + its editor without any window, feeds audio
// through the processor in real time, replays scripted mouse / keyboard / parameter actions and
// writes PNG snapshots of the editor. Used to look at the UI and to test interactions from the
// command line.
//
// Options (processed strictly in the order given; coordinates are editor pixels):
//   --size WxH             resize the editor
//   --scale S              snapshot pixel scale (default 2 = "retina")
//   --rate SR  --block N   audio configuration (must precede the first action; default 48000 / 512)
//   --signal NAME          pink | white | music | silence | sine:<Hz>   (default music)
//   --level DB             RMS-ish level of the test signal in dBFS (default -18)
//   --state FILE           load plugin state previously written by --save-state
//   --save-state FILE
//   --set ID=VALUE         set a parameter by ID (real-world value; choices by index; bools 0/1)
//   --run SECONDS          process audio in real time for SECONDS while the UI message loop runs
//   --mods LIST            modifiers for the following mouse actions: shift,cmd,alt,ctrl or none
//   --hover X,Y            mouse move
//   --click X,Y            left click            --rclick X,Y   right click
//   --dclick X,Y           left double click
//   --drag X1,Y1,X2,Y2     left-button drag in 12 steps
//   --wheel X,Y,DELTA      mouse wheel (DELTA > 0 = up)
//   --key NAME             delete | backspace | escape | return | space | tab | up | down | left | right | <char>
//   --shot FILE.png        snapshot of the editor (plus FILE.popupN.png for any open popup windows)
//   --dump-params          print every parameter that differs from its default
//   --dump-tree            print the component tree (class, name, bounds in editor coordinates)

#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_gui_basics/juce_gui_basics.h>

#include "platform.h"

#if ! JUCE_WINDOWS
 #include <cxxabi.h>
#endif
#include <iostream>
#include <random>

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter();

namespace
{
void pump (double seconds)
{
    pumpMessages (seconds);
}

//======================================================================================
struct TestSignal
{
    juce::String kind = "music";
    double sampleRate = 48000.0;
    float gain = 0.125f;
    double sineHz = 1000.0;

    std::mt19937 rng { 20261128u };
    std::uniform_real_distribution<float> uni { -1.0f, 1.0f };
    float b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0; // pink filter state
    double phase = 0.0, t = 0.0;

    float pink()
    {
        const float w = uni (rng);
        b0 = 0.99886f * b0 + w * 0.0555179f;
        b1 = 0.99332f * b1 + w * 0.0750759f;
        b2 = 0.96900f * b2 + w * 0.1538520f;
        b3 = 0.86650f * b3 + w * 0.3104856f;
        b4 = 0.55000f * b4 + w * 0.5329522f;
        b5 = -0.7616f * b5 - w * 0.0168980f;
        const float out = b0 + b1 + b2 + b3 + b4 + b5 + b6 + w * 0.5362f;
        b6 = w * 0.115926f;
        return out * 0.2f;
    }

    float next()
    {
        const double twoPi = juce::MathConstants<double>::twoPi;
        t += 1.0 / sampleRate;
        if (kind == "silence")
            return 0.0f;
        if (kind == "white")
            return gain * uni (rng);
        if (kind == "pink")
            return gain * 2.0f * pink();
        if (kind == "sine")
        {
            phase += twoPi * sineHz / sampleRate;
            return gain * 1.414f * (float) std::sin (phase);
        }
        // "music": pink bed + a kick every half second + a few harmonic tones
        const double beat = std::fmod (t, 0.5);
        const double kickFreq = 45.0 + 120.0 * std::exp (-beat * 30.0);
        phase += twoPi * kickFreq / sampleRate;
        const float kick = (float) (std::sin (phase) * std::exp (-beat * 9.0));
        float tones = 0.0f;
        for (int h = 1; h <= 6; ++h)
            tones += (float) (std::sin (twoPi * 220.0 * h * t) / (h * 1.5));
        return gain * (1.6f * pink() + 1.2f * kick + 0.35f * tones);
    }
};

//======================================================================================
struct Driver
{
    std::unique_ptr<juce::AudioProcessor> processor;
    std::unique_ptr<juce::AudioProcessorEditor> editor;
    TestSignal signal;
    double sampleRate = 48000.0;
    int blockSize = 512;
    float scale = 2.0f;
    bool prepared = false;
    juce::ModifierKeys mods;
    juce::Point<float> lastMouse;

    void ensureStarted()
    {
        if (processor == nullptr)
            processor.reset (createPluginFilter());

        if (! prepared)
        {
            processor->setRateAndBufferSizeDetails (sampleRate, blockSize);
            processor->prepareToPlay (sampleRate, blockSize);
            signal.sampleRate = sampleRate;
            prepared = true;
        }

        if (editor == nullptr)
        {
            editor.reset (processor->createEditorAndMakeActive());
            if (editor == nullptr)
            {
                std::cerr << "createEditorAndMakeActive() returned null\n";
                std::exit (2);
            }
            editor->setVisible (true);
            pump (0.05);
        }
    }

    void run (double seconds)
    {
        ensureStarted();
        const int numCh = juce::jmax (processor->getTotalNumInputChannels(), processor->getTotalNumOutputChannels(), 1);
        const int mainIn = processor->getBusCount (true) > 0 ? processor->getChannelCountOfBus (true, 0) : 0;
        juce::AudioBuffer<float> buffer (numCh, blockSize);
        juce::MidiBuffer midi;

        const double start = juce::Time::getMillisecondCounterHiRes();
        double processed = 0.0;
        for (;;)
        {
            const double elapsed = (juce::Time::getMillisecondCounterHiRes() - start) / 1000.0;
            if (elapsed >= seconds)
                break;
            while (processed < elapsed * sampleRate)
            {
                buffer.clear();
                for (int i = 0; i < blockSize; ++i)
                {
                    const float s = signal.next();
                    for (int ch = 0; ch < numCh; ++ch)
                    {
                        // main input gets the signal; any further channels (side-chain) get a
                        // decorrelated, slightly quieter copy so side-chain features have input
                        const float v = ch < mainIn ? (ch == 1 ? s * 0.92f : s) : s * 0.7f;
                        buffer.setSample (ch, i, v);
                    }
                }
                midi.clear();
                processor->processBlock (buffer, midi);
                processed += blockSize;
            }
            pump (0.004);
        }
    }

    //----------------------------------------------------------------------------------
    juce::Component* targetAt (juce::Point<float> p, juce::Point<float>& local)
    {
        ensureStarted();
        auto* c = editor->getComponentAt (p.roundToInt());
        if (c == nullptr)
            c = editor.get();
        local = c->getLocalPoint (editor.get(), p);
        return c;
    }

    juce::MouseEvent makeEvent (juce::Component* c, juce::Point<float> local, juce::ModifierKeys m,
                                juce::Point<float> downLocal, int clicks, bool dragged)
    {
        const auto now = juce::Time::getCurrentTime();
        return juce::MouseEvent (juce::Desktop::getInstance().getMainMouseSource(), local, m,
                                 juce::MouseInputSource::defaultPressure,
                                 juce::MouseInputSource::defaultOrientation,
                                 juce::MouseInputSource::defaultRotation,
                                 juce::MouseInputSource::defaultTiltX,
                                 juce::MouseInputSource::defaultTiltY,
                                 c, c, now, downLocal, now, clicks, dragged);
    }

    void hover (juce::Point<float> p)
    {
        juce::Point<float> local;
        auto* c = targetAt (p, local);
        c->mouseEnter (makeEvent (c, local, mods, local, 0, false));
        c->mouseMove (makeEvent (c, local, mods, local, 0, false));
        lastMouse = p;
        pump (0.03);
    }

    void click (juce::Point<float> p, bool right, int clicks)
    {
        hover (p);
        juce::Point<float> local;
        auto* c = targetAt (p, local);
        juce::Component::SafePointer<juce::Component> safe (c);
        const auto button = right ? juce::ModifierKeys::rightButtonModifier : juce::ModifierKeys::leftButtonModifier;
        const auto down = mods.withFlags (button);
        for (int i = 1; i <= clicks; ++i)
        {
            if (safe == nullptr)
                break;
            safe->mouseDown (makeEvent (c, local, down, local, i, false));
            pump (0.02);
            if (safe == nullptr)
                break;
            safe->mouseUp (makeEvent (c, local, down, local, i, false));
            pump (0.02);
            if (i == 2 && safe != nullptr)
                safe->mouseDoubleClick (makeEvent (c, local, down, local, 2, false));
        }
        pump (0.05);
    }

    void drag (juce::Point<float> a, juce::Point<float> b)
    {
        hover (a);
        juce::Point<float> localA;
        auto* c = targetAt (a, localA);
        juce::Component::SafePointer<juce::Component> safe (c);
        const auto down = mods.withFlags (juce::ModifierKeys::leftButtonModifier);
        c->mouseDown (makeEvent (c, localA, down, localA, 1, false));
        const int steps = 12;
        for (int i = 1; i <= steps && safe != nullptr; ++i)
        {
            const auto p = a + (b - a) * ((float) i / (float) steps);
            const auto local = c->getLocalPoint (editor.get(), p);
            c->mouseDrag (makeEvent (c, local, down, localA, 1, true));
            pump (0.01);
        }
        if (safe != nullptr)
            c->mouseUp (makeEvent (c, c->getLocalPoint (editor.get(), b), down, localA, 1, true));
        lastMouse = b;
        pump (0.05);
    }

    void wheel (juce::Point<float> p, float delta)
    {
        hover (p);
        juce::Point<float> local;
        auto* c = targetAt (p, local);
        juce::MouseWheelDetails d;
        d.deltaX = 0.0f;
        d.deltaY = delta;
        d.isReversed = false;
        d.isSmooth = false;
        d.isInertial = false;
        c->mouseWheelMove (makeEvent (c, local, mods, local, 0, false), d);
        pump (0.05);
    }

    void key (const juce::String& name)
    {
        ensureStarted();
        int code = 0;
        juce::juce_wchar ch = 0;
        if (name == "delete") code = juce::KeyPress::deleteKey;
        else if (name == "backspace") code = juce::KeyPress::backspaceKey;
        else if (name == "escape") code = juce::KeyPress::escapeKey;
        else if (name == "return") code = juce::KeyPress::returnKey;
        else if (name == "space") { code = juce::KeyPress::spaceKey; ch = ' '; }
        else if (name == "tab") code = juce::KeyPress::tabKey;
        else if (name == "up") code = juce::KeyPress::upKey;
        else if (name == "down") code = juce::KeyPress::downKey;
        else if (name == "left") code = juce::KeyPress::leftKey;
        else if (name == "right") code = juce::KeyPress::rightKey;
        else if (name.isNotEmpty()) { ch = name[0]; code = (int) juce::CharacterFunctions::toUpperCase (ch); }

        const juce::KeyPress kp (code, mods, ch);
        // deliver to the component under the last mouse position first, then walk up to the editor
        juce::Point<float> local;
        juce::Component* c = targetAt (lastMouse, local);
        while (c != nullptr)
        {
            if (c->keyPressed (kp))
                break;
            if (c == editor.get())
                break;
            c = c->getParentComponent();
        }
        pump (0.05);
    }

    //----------------------------------------------------------------------------------
    static bool writePng (const juce::Image& img, const juce::File& file)
    {
        file.deleteFile();
        file.getParentDirectory().createDirectory();
        juce::FileOutputStream os (file);
        if (! os.openedOk())
            return false;
        juce::PNGImageFormat png;
        return png.writeImageToStream (img, os);
    }

    void shot (const juce::File& file)
    {
        ensureStarted();
        pump (0.05);
        const auto img = editor->createComponentSnapshot (editor->getLocalBounds(), false, scale);
        if (! writePng (img, file))
        {
            std::cerr << "could not write " << file.getFullPathName() << "\n";
            std::exit (3);
        }
        std::cout << "wrote " << file.getFullPathName() << " (" << img.getWidth() << "x" << img.getHeight() << ")\n";

        // any other top-level component (popup menu, call-out, tooltip window...)
        auto& desktop = juce::Desktop::getInstance();
        int popupIndex = 0;
        for (int i = 0; i < desktop.getNumComponents(); ++i)
        {
            auto* c = desktop.getComponent (i);
            if (c == nullptr || c == editor.get() || ! c->isVisible() || c->getWidth() <= 0 || c->getHeight() <= 0)
                continue;
            const auto popupFile = file.getSiblingFile (file.getFileNameWithoutExtension()
                                                        + ".popup" + juce::String (++popupIndex) + ".png");
            writePng (c->createComponentSnapshot (c->getLocalBounds(), false, scale), popupFile);
            std::cout << "wrote " << popupFile.getFullPathName() << " (top-level window at "
                      << c->getScreenBounds().toString() << ")\n";
        }
    }

    //----------------------------------------------------------------------------------
    juce::RangedAudioParameter* findParam (const juce::String& id)
    {
        for (auto* p : processor->getParameters())
            if (auto* r = dynamic_cast<juce::RangedAudioParameter*> (p))
                if (r->getParameterID() == id)
                    return r;
        return nullptr;
    }

    void setParam (const juce::String& assignment)
    {
        ensureStarted();
        const auto id = assignment.upToFirstOccurrenceOf ("=", false, false).trim();
        const auto value = assignment.fromFirstOccurrenceOf ("=", false, false).trim().getFloatValue();
        if (auto* p = findParam (id))
        {
            p->beginChangeGesture();
            p->setValueNotifyingHost (p->convertTo0to1 (value));
            p->endChangeGesture();
            pump (0.03);
        }
        else
        {
            std::cerr << "unknown parameter id: " << id << "\n";
            std::exit (4);
        }
    }

    void dumpParams()
    {
        ensureStarted();
        pump (0.05);
        for (auto* p : processor->getParameters())
            if (auto* r = dynamic_cast<juce::RangedAudioParameter*> (p))
                if (std::abs (r->getValue() - r->getDefaultValue()) > 1.0e-6f)
                    std::cout << "param " << r->getParameterID() << " = " << r->getCurrentValueAsText()
                              << "  (plain " << r->convertFrom0to1 (r->getValue()) << ")\n";
    }

    static juce::String className (juce::Component& c)
    {
       #if JUCE_WINDOWS
        return typeid (c).name();
       #else
        int status = 0;
        const char* mangled = typeid (c).name();
        char* demangled = abi::__cxa_demangle (mangled, nullptr, nullptr, &status);
        juce::String s (status == 0 && demangled != nullptr ? demangled : mangled);
        std::free (demangled);
        return s;
       #endif
    }

    void dumpTree (juce::Component& c, int depth)
    {
        const auto b = editor->getLocalArea (&c, c.getLocalBounds());
        std::cout << juce::String::repeatedString ("  ", depth) << className (c);
        if (c.getName().isNotEmpty())
            std::cout << " \"" << c.getName() << "\"";
        if (c.getComponentID().isNotEmpty())
            std::cout << " #" << c.getComponentID();
        std::cout << "  [" << b.getX() << "," << b.getY() << " " << b.getWidth() << "x" << b.getHeight() << "]"
                  << (c.isVisible() ? "" : " (hidden)") << "\n";
        for (auto* child : c.getChildren())
            dumpTree (*child, depth + 1);
    }
};

juce::Array<float> numbers (const juce::String& s)
{
    juce::Array<float> out;
    for (auto& t : juce::StringArray::fromTokens (s, ",x", ""))
        out.add (t.trim().getFloatValue());
    return out;
}
} // namespace

int main (int argc, char** argv)
{
    juce::ScopedJuceInitialiser_GUI juceInit;
    int exitCode = 0;
    {
        Driver d;
        juce::StringArray args;
        for (int i = 1; i < argc; ++i)
            args.add (juce::String::fromUTF8 (argv[i]));

        auto need = [&] (int& i) -> juce::String
        {
            if (i + 1 >= args.size())
            {
                std::cerr << "missing value after " << args[i] << "\n";
                std::exit (1);
            }
            return args[++i];
        };
        auto fileArg = [] (const juce::String& s) { return juce::File::getCurrentWorkingDirectory().getChildFile (s); };

        if (args.isEmpty())
        {
            std::cerr << "usage: see the comment at the top of tools/snapshot.cpp\n";
            return 1;
        }

        for (int i = 0; i < args.size(); ++i)
        {
            const auto a = args[i];
            if (a == "--rate") d.sampleRate = need (i).getDoubleValue();
            else if (a == "--block") d.blockSize = need (i).getIntValue();
            else if (a == "--scale") d.scale = need (i).getFloatValue();
            else if (a == "--level") d.signal.gain = juce::Decibels::decibelsToGain (need (i).getFloatValue());
            else if (a == "--signal")
            {
                const auto s = need (i);
                if (s.startsWith ("sine"))
                {
                    d.signal.kind = "sine";
                    if (s.contains (":"))
                        d.signal.sineHz = s.fromFirstOccurrenceOf (":", false, false).getDoubleValue();
                }
                else
                    d.signal.kind = s;
            }
            else if (a == "--size" || a == "--resize")
            {
                const auto n = numbers (need (i));
                d.ensureStarted();
                if (n.size() == 2)
                    d.editor->setSize ((int) n[0], (int) n[1]);
                pump (0.05);
            }
            else if (a == "--state")
            {
                d.ensureStarted();
                juce::MemoryBlock mb;
                if (fileArg (need (i)).loadFileAsData (mb))
                    d.processor->setStateInformation (mb.getData(), (int) mb.getSize());
                else
                    std::cerr << "could not read state file\n";
                pump (0.1);
            }
            else if (a == "--save-state")
            {
                d.ensureStarted();
                juce::MemoryBlock mb;
                d.processor->getStateInformation (mb);
                fileArg (need (i)).replaceWithData (mb.getData(), mb.getSize());
            }
            else if (a == "--set") d.setParam (need (i));
            else if (a == "--run") d.run (need (i).getDoubleValue());
            else if (a == "--mods")
            {
                const auto list = need (i);
                int flags = 0;
                if (list.contains ("shift")) flags |= juce::ModifierKeys::shiftModifier;
                if (list.contains ("cmd")) flags |= juce::ModifierKeys::commandModifier;
                if (list.contains ("alt")) flags |= juce::ModifierKeys::altModifier;
                if (list.contains ("ctrl")) flags |= juce::ModifierKeys::ctrlModifier;
                d.mods = juce::ModifierKeys (flags);
            }
            else if (a == "--hover") { const auto n = numbers (need (i)); d.hover ({ n[0], n[1] }); }
            else if (a == "--click") { const auto n = numbers (need (i)); d.click ({ n[0], n[1] }, false, 1); }
            else if (a == "--rclick") { const auto n = numbers (need (i)); d.click ({ n[0], n[1] }, true, 1); }
            else if (a == "--dclick") { const auto n = numbers (need (i)); d.click ({ n[0], n[1] }, false, 2); }
            else if (a == "--drag") { const auto n = numbers (need (i)); d.drag ({ n[0], n[1] }, { n[2], n[3] }); }
            else if (a == "--wheel") { const auto n = numbers (need (i)); d.wheel ({ n[0], n[1] }, n[2]); }
            else if (a == "--key") d.key (need (i));
            else if (a == "--shot") d.shot (fileArg (need (i)));
            else if (a == "--dump-params") d.dumpParams();
            else if (a == "--dump-tree") { d.ensureStarted(); d.dumpTree (*d.editor, 0); }
            else
            {
                std::cerr << "unknown option: " << a << "\n";
                exitCode = 1;
                break;
            }
        }

        // A host tells the processor before it deletes the editor; JUCE asserts if we do not.
        if (d.editor != nullptr && d.processor != nullptr)
            d.processor->editorBeingDeleted (d.editor.get());
        d.editor.reset();
        if (d.processor != nullptr && d.prepared)
            d.processor->releaseResources();
        d.processor.reset();
        pump (0.05);
    }
    return exitCode;
}
