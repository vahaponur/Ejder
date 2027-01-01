#pragma once
// What the command line tools need from the system: a message loop that runs for a given time.
#include <juce_events/juce_events.h>

#if JUCE_MAC
 #include <CoreFoundation/CoreFoundation.h>

inline void pumpMessages (double seconds) { CFRunLoopRunInMode (kCFRunLoopDefaultMode, seconds, false); }
#else
namespace juce::detail
{
// JUCE's own step of the loop. (MessageManager::runDispatchLoopUntil() is not compiled in: the
// plugin is built without modal loops.)
bool dispatchNextMessageOnSystemQueue (bool returnIfNoPendingMessages);
} // namespace juce::detail

inline void pumpMessages (double seconds)
{
    const double end = juce::Time::getMillisecondCounterHiRes() + 1000.0 * seconds;
    do
    {
        if (! juce::detail::dispatchNextMessageOnSystemQueue (true))
            juce::Thread::sleep (1);
    }
    while (juce::Time::getMillisecondCounterHiRes() < end);
}
#endif
