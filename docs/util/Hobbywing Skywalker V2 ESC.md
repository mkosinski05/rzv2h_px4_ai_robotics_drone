
On the [Hobbywing Skywalker 40A V2 ESC](https://www.google.com/search?ibp=oshop&prds=pvt:hg,pvo:29,mid:576462576310155313,imageDocid:3152278142070624068,gpcid:3605616549185473536,headlineOfferDocid:9652611377719755718,catalogid:1836654220942992436,productDocid:6618075174854495053,rds:PC_9085912807037513068%7CPROD_PC_9085912807037513068&q=product&sa=X&ved=2ahUKEwi997P9kpCYAxXuI0QIHWe0PXMQxa4PeggIAggBCA8QAQ), the **White, Red, and Black** wires form the main 3-pin throttle cable, while the standalone **Yellow** wire serves as a dual-purpose signal wire for reverse braking and programming. [[1](https://www.hobbywing.com/en/uploads/file/20230321/69381b562c41439ee4451c7152905f10.pdf)]

You can ==read or download the official specifications and instructions in the Hobbywing Skywalker V2 User Manual==. [[1](https://www.hobbywing.com/en/uploads/file/20230321/69381b562c41439ee4451c7152905f10.pdf)]

Key Specifications

- **Microprocessor**: 32-bit uP (up to 96MHz) with DEO (Driving Efficiency Optimization) technology
- **Continuous / Peak Current**: 40A / 60A
- **Input Voltage**: 3S–4S LiPo
- **Default Throttle Range**: 1100µs – 1940µs
- **Programming**: LED program box or radio transmitter [[1](https://www.hobbywing.com/en/uploads/file/20230321/69381b562c41439ee4451c7152905f10.pdf)]

Core Features & Protections

- **Brake Modes**: Normal brake, Reverse brake, Linear reverse brake, and Brake disabled [[1](https://www.hobbywingdirect.com/products/skywalker-esc-40a)]
- **Search Mode**: Emits alarm beeps after a set time (Off, 5 min, 10 min, 15 min) to help locate a downed aircraft [[1](https://www.hobbywingdirect.com/products/skywalker-esc-40a), [2](https://pyrodrone.com/products/hobbywing-skywalker-esc-40a-v2-for-airplane-and-wing)]
- **Separate Programming Cable**: Dedicated plug for connecting an LED program box [[1](https://www.hobbywing.com/en/uploads/file/20230321/69381b562c41439ee4451c7152905f10.pdf)]
- **Protections**: Start-up protection, thermal protection (ESC/capacitor > 120°C), throttle signal loss (> 0.25s), overload, low voltage, and abnormal input voltage [[1](https://www.hobbywing.com/en/uploads/file/20230321/69381b562c41439ee4451c7152905f10.pdf)]

If you'd like, let me know:

- Are you trying to **calibrate the throttle** or **change a specific setting** (like brake or search mode)?
- Are you programming via **transmitter sticks** or an **LED program box**?

I can walk you through the exact steps.

Per the Hobbywing Skywalker V2 User Manual, each wire serves a specific function:

|Wire Color|Cable Grouping|Pin Label / Function|Connection Point|
|---|---|---|---|
|**White**|3-Pin Throttle Cable|**Throttle Signal (S)**|Throttle (TH) signal pin on receiver or flight controller.|
|**Red**|3-Pin Throttle Cable|**BEC Power (+5V)**|Positive (+) power rail on receiver or flight controller.|
|**Black**|3-Pin Throttle Cable|**BEC Ground (GND)**|Negative (-) ground rail on receiver or flight controller.|
|**Yellow**|Separate Single Lead|**Reverse Brake / Programming Signal**|Any vacant receiver channel (for Reverse Brake) OR the programming port (`Ω`) on a [Hobbywing LED Program Box](https://www.google.com/url?sa=i&source=web&rct=j&url=https://support.hobbywingdirect.com/hc/en-us/articles/31203361135507-Skywalker-V2-15A-100A-Programming-With-LED-Program-Card&ved=2ahUKEwi997P9kpCYAxXuI0QIHWe0PXMQy_kOeggIAggBCBIQBg&opi=89978449&cd&psig=AOvVaw2zUYG2T9HQSs6rW2hX5i-d&ust=1795044227177000).|

Key Wiring Notes

- **BEC Power Isolation.** If you are connecting the 3-pin throttle cable to a flight controller that already has its own dedicated BEC or power supply, disconnect or isolate the **Red (+5V)** wire to prevent voltage conflicts while keeping the **White (Signal)** and **Black (Ground)** wires connected.
- **Reverse Brake Mode.** The **Yellow** wire only needs to be plugged into a receiver channel if you enable the Reverse Brake or Linear Reverse Brake mode in the ESC settings. Leave it unplugged if you are using Normal Brake or have the brake disabled. [[1](https://www.hobbywingdirect.com/products/skywalker-esc-40a), [2](https://www.hobbywing.com/en/uploads/file/20230321/69381b562c41439ee4451c7152905f10.pdf)]
- **Program Box Connection.** To program the ESC, plug the 3-pin cable into the power port (`- +`) and the single **Yellow** wire into the signal pin of the programming port (`- + Ω`) on the LED program card. [[1](https://support.hobbywingdirect.com/hc/en-us/articles/31203361135507-Skywalker-V2-15A-100A-Programming-With-LED-Program-Card)]

Are you connecting this ESC to a **flight controller** (like Pixhawk/PX4) or a **standard RC receiver**, or do you need help setting up the **reverse brake channel**?