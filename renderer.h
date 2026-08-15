#include <renderer/CharacterDisplayRenderer.h>

class Renderer : public CharacterDisplayRenderer {
public:
    Renderer::Renderer(LiquidCrystalAdapter* display, int cols, int rows) : CharacterDisplayRenderer(display, cols, rows) { }
    // Create a public function to access or change the protected variable
    void setStartTime(unsigned long newTime) {
        startTime = newTime; // Allowed because child classes can access protected members
    }

    unsigned long getStartTime() {
        return startTime;
    }
};
