class DeltaTime {
  public:
    float delta; // delta time in seconden

    void init();
    void update();

  private:
    unsigned long vorigetijd; // vorige tijd in microseconden 
    unsigned long huidigetijd; // huidige tijd in microseconden
};