# Medical Pivot — Market Research & Positioning Options

_Generated 2026-08-08 by a 6-agent workflow (5 market/academic/regulatory researchers + positioning strategist). Raw English detail._


## Gap statement

No existing system — commercial or academic — combines (a) mobility to the person, (b) medication carrying, and (c) far-field on-robot voice control that survives the robot's own motor noise. Surviving home dispensers (Hero, MedMinder, MedaCube, Evondos/Medido with 20,000+ clients) are all stationary and documented as failing exactly the mobility-impaired users who need them most, while the two voice-first dispensers (Pillo/Pria) died of corporate divestiture, not user rejection. Hospital delivery AMRs (Aethon TUG at $75k–140k in 500+ hospitals, Swisslog Relay, Diligent Moxi) transport medication daily but accept no voice commands at all — interaction is touchscreens, kiosks, and badges — and the MultiCare/Moxi failure shows the field's weak point is precisely human-robot interaction, not payload mechanics. The closest academic prototype (Frontiers in Robotics & AI 2021, Turtlebot2) reached only 75% first-pass command accuracy and never addressed ego-noise, and a July 2025 systematic review of robot-assisted medication management found just 6 studies worldwide. The thesis can therefore credibly claim the intersection — "first low-cost mobile medication courier evaluated with ego-noise-robust far-field ASR, always-on ~200 ms safety-stop KWS, and acoustic user localization" — as a system-level contribution, provided it never claims novelty for dispensing, delivery, or voice control individually, and never claims clinical outcomes.


## Positioning options


### Medication Courier (logistics-pure framing) — score 7/10

**Назва (укр.):** Завадостійка до власних шумів голосова взаємодія з низьковартісним гусеничним мобільним роботом для підвезення ліків в умовах домашнього догляду

**Title (en):** Ego-noise-robust voice interaction for a low-cost tracked mobile robot for medication delivery in home care

**Positioning:** The robot IS a voice-controlled assistive logistics aid — a 'last 10 meters' courier that brings a caregiver-prepared, sealed medication container to a person who cannot easily walk to a stationary dispenser. The user is a home-care recipient with limited mobility (elderly person, wartime amputee, post-stroke patient) plus the family caregiver who loads and commands it. The problem it solves: every surviving commercial dispenser assumes the patient comes to the device; this one comes to the patient. It deliberately mirrors the unregulated TUG/Relay/Moxi logistics precedent — a human loads, a human receives, the robot never schedules, doses, or decides.

**What changes:** Science: zero changes. Application layer: existing voice-taught named locations become care waypoints ('кухня', 'бабусине крісло'); existing courier missions are renamed medication rounds; payload is an ordinary sealed pill organizer strapped to the deck — no arm, no lock, no new actuators. Motivation chapter is rewritten around WHO ~50% adherence, $258–290B US cost, stationary-dispenser limitation (documented in reviews and patent prior art), and Ukrainian home-care data (51% of over-70s live alone, caregiver exodus). Related-work chapter adds the Frontiers 2021 Turtlebot2 paper as the named head-to-head baseline (75% accuracy, ego-noise unhandled). Demo narrative is re-scripted; nothing else moves.

**Voice justification:** In this framing the target user definitionally cannot chase a touchscreen: accessibility literature (2024–25 peer-reviewed studies, AARP data) documents voice as THE interface for users with low vision, tremor, or low mobility. And the moment medication delivery becomes mobile, motor noise corrupts the microphones exactly when commands matter — a stationary dispenser never had ego-noise because it has no motors. Every approved component maps 1:1: noise-robust ASR = commanding a moving robot without walking to it; ~200 ms 'stop' = instant verbal override near a frail person (the exact failure nurses reported about Moxi: 'annoying', 'in the way'); DoA 'come here' = a bedridden user summoning medication with no smartphone.

**Demo moment:** Staged living room. Presenter clips a sealed pill organizer onto the robot, says 'Відвези ліки до бабусиного крісла' while the motors are already whirring — robot verbally confirms and sets off across the room. Mid-drive the presenter, now seated across the room as 'the patient', shouts 'Стоп!' over full motor noise; the robot freezes within a beat. 'Продовжуй' — it resumes, arrives at the taught chair, and announces 'Ліки доставлено.' One take, 30 seconds, and the caption writes itself: 'A $500 robot doing what a $140k hospital robot can't — taking voice commands while driving.'

**Risks:** Committee skepticism is the main risk: 'this is your old courier with a medical sticker' — the application-layer novelty is thin (a payload rename), so the entire medical claim rests on the motivation chapter and demo script rather than any new implemented capability. A hostile examiner may ask why medication rather than any other object, and the honest answer is 'framing'. Minimal regulatory risk (pure logistics precedent) and minimal scope creep, but also minimal LinkedIn wow-factor beyond the existing plan. Must still avoid 'improves adherence' phrasing — adherence numbers are motivation, never a claimed outcome.


### Secure Voice-Gated Courier (chain-of-custody framing) — score 8.5/10

**Назва (укр.):** Методи завадостійкої голосової взаємодії з мобільним роботом-кур'єром для захищеного підвезення ліків людям з обмеженою мобільністю

**Title (en):** Ego-noise-robust voice interaction for a low-cost mobile robot performing secure medication delivery to users with limited mobility

**Positioning:** The robot IS a miniature chain-of-custody medication courier — the hobby-class conceptual twin of Swisslog Relay's locked temperature-controlled compartment and Keenon W3's audit-logged drawers, at 1/100th the price. A caregiver loads pills into a servo-lidded compartment that locks for transit and opens only through an authorized voice interaction at the taught destination, with every opening written to a simple event log. The user is the same home-care dyad (mobility-limited recipient + caregiver), and the problem it solves is the full loop stationary dispensers can't close: secure custody in motion plus hands-free receipt. Delivery ('підвезення') is primary; the locked lid makes controlled hand-over ('видача') an honest secondary feature without dosing logic.

**What changes:** Science: zero changes. Hardware: drop the RoArm-M2-S, build the ~$20 servo-lidded compartment (one hobby servo + microswitch + printed lid) — cheaper, more reliable, and exactly what real medication robots use (locked drawers, not manipulators; Moxi's arm is famously mostly decorative). Application layer adds two small ROS 2 nodes: a lid-controller in the mission state machine (locked in transit → unlockable only at destination waypoint after voice confirmation dialog) and an event logger (timestamped openings — a hobby-scale MedEx). Motivation chapter as in Option 1 plus the chain-of-custody vocabulary borrowed from TUG/Relay/Keenon. A 'scope and non-claims' paragraph explicitly cites MDCG 2019-11 and 21 CFR 880.6315 as boundaries deliberately respected: no scheduling, no dose logic, human loads and human receives.

**Voice justification:** Voice gains a second, load-bearing role: it is not only the control channel but the custody channel. The compartment opens only after a spoken confirmation dialog at the destination — meaning the safety-relevant utterance happens at close range to a robot whose motors just ran or are still idling, which is precisely the ego-noise condition the approved science addresses. The mitigation ladder now protects a gated action, not just a navigation command, which raises the stakes of every WER point in the evaluation: a misrecognized confirmation is a locked lid or a false opening, giving the accuracy-under-noise experiments an application-meaningful cost function. DoA 'come here' plus voice-gated opening is a full hands-free loop no surveyed commercial or academic system offers.

**Demo moment:** Same staged room, one continuous shot: caregiver-presenter loads pills, closes the lid — audible servo lock — and commands 'Відвези вечірні ліки до бабусиного крісла' over motor noise. Robot drives; presenter (now the seated 'patient') calls 'Їдь сюди' from a chair the robot wasn't heading to — it turns toward the voice (DoA) and approaches. Patient asks for the medication; robot asks for confirmation; on the spoken confirmation the lid pops open on camera. Yell 'Стоп' once mid-run for the safety beat. Closing frame: the terminal showing the event-log line 'compartment opened, 19:02, крісло'. The physical clunk of a lid unlocking on voice command is the single most shareable 3 seconds available in this project.

**Risks:** Moderate scope creep: the lid, its state machine, and the log are genuinely new work (est. 2–4 weeks incl. sim), and any temptation to add real biometrics must be resisted — the thesis must say 'authorized voice interaction' (a dialog pattern) and never claim spoofing-resistant authentication, since replay attacks would sink that claim in one committee question. Slight regulatory sensitivity: if the lid ever opens on a schedule rather than on human command, it drifts toward FDA 880.6315 territory — the design rule 'lid opens only on a person's spoken request, never autonomously' must be stated and kept. Demo has one more failure mode (servo/dialog) than Option 1, so rehearse a fallback take.


### Summonable Care Assistant (reminder-and-transport framing) — score 6.5/10

**Назва (укр.):** Завадостійка голосова взаємодія з асистивним мобільним роботом для нагадування та підвезення ліків в умовах домашнього догляду за людьми похилого віку

**Title (en):** Ego-noise-robust voice interaction for an assistive mobile robot providing medication reminders and delivery in elder home care

**Positioning:** The robot IS a voice-first assistive companion for aging-in-place and Ukrainian wartime rehabilitation: at caregiver-set times it announces a reminder, carries the caregiver-prepared dose to the person wherever they are (taught location or DoA-summoned), and opens its secure compartment only for an enrolled voice — an ElliQ that can move, a Labrador Retriever with real on-robot far-field speech, a Pria that comes to the bed. The user is an older adult living alone (51% of Ukrainian over-70s) with a remote family caregiver configuring it. It solves the whole documented triangle: stationary dispensers can't move, mobile robots outsource voice to a cloud Echo, and companions can't carry.

**What changes:** Science: zero changes — but the application layer grows three features: (1) caregiver-set spoken reminders (kept as simple predetermined-schedule prompts, explicitly the category MDCG 2019-11 and FDA enforcement discretion classify as non-medical); (2) the Option-2 servo-lidded compartment; (3) lightweight speaker enrollment so the lid prefers the enrolled voice — presented honestly as a convenience/personalization feature evaluated under ego-noise, a combination the literature shows exists only in patents, with hardened verification declared future work. Adds a small usability evaluation (5–8 healthy volunteers, university bioethics approval, SUS questionnaire + task success) to satisfy the user-centered-design emphasis of the 2025 Maleki review. Motivation chapter leads with the Ukrainian data (7.4% disability, ~100,000 amputations, caregiver exodus) plus an ethics section using MEESTAR dimensions.

**Voice justification:** Here voice is the entire product, end to end: the reminder is spoken, the acknowledgment is spoken, the summons is acoustic (DoA), the hand-over is voice-gated by speaker identity, and the safety override is a 200 ms keyword — there is no screen, app, or button anywhere in the loop, which is exactly what the 2024–25 accessibility literature says low-vision/low-dexterity elderly users need. Every one of these utterances happens near or on a moving noise source, so the approved ego-noise science is not one feature among several but the enabling condition for the whole system; the elderly-ASR literature (22–48% WER even after fine-tuning) additionally justifies the constrained grammar and confirmation dialogs as safety-critical design, not simplifications.

**Demo moment:** One continuous 30-second shot with a chapter structure: robot at its dock speaks 'Час вечірніх ліків' and sets off toward the taught chair; the presenter-as-patient, sitting somewhere else, calls 'Я тут, їдь сюди' — robot re-orients to the voice and approaches; a phone on the table plays a stranger's recorded 'відкрий' — lid stays shut; the patient says it live — lid opens; as the robot later reverses past a walker prop, 'Стоп!' freezes it instantly. Four beats, each showcasing one approved scientific component, filmable with one robot, one presenter, and a phone.

**Risks:** Highest overclaim surface: 'assistive companion' language edges toward 'compensates for disability' (itself a medical-device claim to avoid), reminders must stay demonstrably schedule-dumb to stay outside remote-medication-management territory, and speaker verification under ego-noise is a publishable research problem in its own right — a master's student can demo it but cannot validate it rigorously in the remaining months, so the committee may attack the weakest chapter. The user study adds ethics-approval lead time (often 1–3 months in Ukrainian universities) and scheduling risk. Scope creep is the central danger: three new features on a 9–12 month clock, where the approved science experiments must remain the priority. If time slips, this degrades gracefully into Option 2 — but a half-built Option 3 defends worse than a finished Option 2.


## Recommendation

Choose Option 2, the Secure Voice-Gated Courier. It is the sweet spot on every axis this thesis actually gets judged on: the science stays untouched but acquires an application-meaningful cost function (a misheard word is now a locked or falsely opened medication lid, not just a missed waypoint); the ~$20 servo lid is two orders of magnitude cheaper and more reliable than the RoArm-M2-S while mirroring what $140k incumbents actually do (locked drawers with audit logs — arms like Moxi's are famously decorative); the regulatory story is airtight because it copies the unregulated Swisslog Relay chain-of-custody pattern and can cite MDCG 2019-11 / 21 CFR 880.6315 as deliberately respected boundaries; and the demo — a lid audibly unlocking on a spoken command from a chair, over motor noise — is the most filmable moment any of the three options offers. Option 1 is the fallback if the semester compresses (Option 2 degrades into it by simply not building the lid), and Option 3's reminder scheduling, speaker enrollment, and user study are best listed in the 'future work' chapter, where they read as vision rather than as unfinished promises. First three concrete steps: (1) This week, write the one-page repositioning kernel — new title («Методи завадостійкої голосової взаємодії з мобільним роботом-кур'єром для захищеного підвезення ліків людям з обмеженою мобільністю»), the intended-purpose statement, and the explicit 'scope and non-claims' paragraph (no scheduling, no dose logic, human loads/human receives, lid opens only on a person's spoken request) — and get supervisor sign-off on the framing before touching hardware. (2) Cancel/skip the RoArm-M2-S order and spec the servo-lidded compartment instead: one hobby servo, microswitch, printed lid on the 35x15 cm deck; simultaneously add the lid-controller and event-logger nodes to the ROS 2 mission state machine and validate the full locked-transit → voice-confirmed-opening flow in Gazebo before any physical build. (3) Lock the evaluation protocol around the named baseline: pull the Frontiers 2021 Turtlebot2 paper's metrics and define the head-to-head experiment matrix (command accuracy stationary vs motors-running vs motors-running + PWM-keyed subtraction, plus stop-KWS latency and DoA error), then storyboard the 30-second demo shot-for-shot so every filmed beat doubles as a reportable experiment condition.


## Research digests


### hospital-logistics

The hospital delivery-robot space in 2024-2026 is a real, growing but consolidation-prone market: hospital logistics robots were about $1.23B in 2025 heading to ~$2.46B by 2032 (10.4% CAGR), with broader hospital logistics+pharmacy robotics estimates at $5.44B (2025) to $14.77B (2033, 13.3% CAGR). The incumbent workhorses are Aethon TUG ($75k-$140k per unit, or $1,500-$2,000/month lease; 140+ hospitals; 50,000+ deliveries/week; MedEx chain-of-custody software for pharmacy runs), Swisslog Relay (locked temperature-controlled compartment for meds/blood/lab specimens; historically ~$2,000/month leases), and Diligent Moxi (iPad-kiosk/text-requested; >$75M raised, then acquired by Serve Robotics in 2025 at only ~$29M common-stock valuation). Chinese vendors Pudu (HolaBot) and Keenon (W3 hospital line; hospitality T10 at $13,500 or $542/month RaaS) push prices an order of magnitude lower. Crucially for this thesis, voice as an INPUT modality is almost entirely absent from commercial hospital robots: staff interact via touchscreens, iPad kiosks, texts from hospital phones, badges, and fingerprint/RFID unlocks; TUG merely SPEAKS ~70 canned phrases as output. The single notable exception is Pudu HolaBot, which uses a "Hola Hola" wake word with a 6-microphone array for sound localization — hardware conceptually identical to the thesis's ReSpeaker XVF3800 approach, validating it as commercially relevant. Known shortcomings are well documented: MultiCare deployed 14 Moxi robots in 2023 and killed the program by 2025-26 because robots got lost between floors, ping-ponged at elevators, needed human escorts, were called "annoying" and "in the way" by nurses, and the cost never matched usage. On the home side, medication dispensing is served only by static devices — Hero ($29.99-$59.99/month + $99.99 fee), MedMinder ($125/month), Pria ($149.99 + $29.99/month, notably voice-commanded with facial recognition) — while the home elderly-care robot market is projected to grow from $1.48B (2025) to $6.12B (2034). Disinfection robots (Xenex LightStrike ~$100k-$125k; UVD Robots $80k-$90k) and telepresence units are adjacent but peripheral. A 2025 mixed-method systematic review on robot-assisted medication management in home/long-term care (PubMed 40685794) and LLM-speech-interface work like VoicePilot (arXiv 2404.04066) confirm the academic timeliness of combining voice interfaces with medication logistics. Net: a low-cost, voice-central mobile medication courier/dispenser for home and eldercare sits in a genuine gap — mobile like TUG/Moxi but three orders of magnitude cheaper, voice-first where incumbents are touchscreen-first, and dispensing-capable where home dispensers are immobile.

**Key facts:**

- Aethon TUG: purchased at $75,000-$140,000 per unit (one hospital bought 25 TUGs for $3.5M ≈ $140k each); leased at $1,500-$2,000/month; deployed in 140+ US hospitals incl. 37 VA hospitals, Stanford, UCSF; 50,000+ deliveries/week; ~370 miles/week per fleet-site; MedEx software provides pharmacy chain-of-custody; compartment access by unique ID + fingerprint
- TUG voice: speaks ~70 canned phrases (e.g. 'departing now') as OUTPUT only — it accepts no voice commands; interaction is via touchscreen and back-end scheduling
- Diligent Moxi: >$75M total VC raised (Series B $30M+ in 2022, $25M in 2023); ~100 robots in 30 hospitals by end-2023; acquired by Serve Robotics in 2025 with common stock valued at only ~$29M — a distressed exit; nurses request it via iPad kiosks or text/call from hospital phones, not voice
- Moxi failure case: MultiCare (WA) deployed 14 Moxi units in 2023 and discontinued by 2025-26 — robots lost their way between floors, struggled at elevators, needed human escorts, nurses called them 'annoying' and 'got in the way', admin said cost didn't match usage (nurse.org, WSNA 2026, Proof News)
- Swisslog Relay (built with Savioke): 3-ft robot with locked, temperature-controlled compartment delivering medications, blood, lab specimens 24/7; operates elevators and doors; comparable Relay leases ran ~$2,000/month (3-year terms); Sept 2025: Diligent Robotics + Swisslog Healthcare announced collaboration combining delivery robots with pharmacy automation
- Pudu HolaBot: 60 kg / 120 L payload, 4 trays, contactless hospital delivery; THE voice exception — 'Hola Hola' wake word with 6-array omnidirectional microphone for real-time sound localization (same concept as thesis's 4-mic ReSpeaker XVF3800 DoA)
- Keenon: hospitality T10 at $13,500 purchase or $542/month RaaS; hospital-grade W3 with RFID-locked compartments, per-opening audit log, integration with Pyxis-style dispensing workflows (pricing unpublished)
- Market size: hospital logistics robots $1.23B (2025) → $1.36B (2026) → $2.46B (2032), CAGR 10.4% (ResearchAndMarkets); hospital robotics logistics+pharmacy $5.44B (2025) → $14.77B (2033), CAGR 13.3% (DataM Intelligence); hospital delivery robot market ~$1.5B (2025) → ~$5B (2035) (WiseGuyReports)
- Home elderly care robot market: $1.48B (2025) → $1.74B (2026) → $6.12B (2034) (Intel Market Research)
- Home medication dispensers are static, not mobile: Hero $29.99/mo (12-mo prepaid) to $59.99/mo no-commitment + $99.99 initiation, manages up to 10 meds; MedMinder $125/mo; Pria (Black+Decker/Pillo Health) $149.99 device + $29.99/mo — dispenses up to 28 doses via VOICE COMMAND, facial recognition, caregiver app
- Disinfection robots (brief): Xenex LightStrike ~$100,000-$125,000 per unit; UVD Robots $80,000-$90,000; high unit cost is the acknowledged adoption barrier
- Academic timeliness: 2025 mixed-method systematic review 'Robot-assisted medication management in home care and long-term care settings' (PubMed 40685794); VoicePilot — LLMs as speech interfaces for physically assistive robots (arXiv 2404.04066, 2024); medication non-adherence in elderly linked to polypharmacy and cognitive decline is the standard motivation in this literature

**Implications for the thesis:**

- The voice gap is real and citable: no major commercial hospital delivery robot (TUG, Relay, Moxi, Keenon W3) accepts voice commands — interaction is touchscreens, kiosks, texts, badges. The thesis's ego-noise-robust voice pipeline addresses a documented interaction-modality gap, and Pudu HolaBot's 6-mic wake-word module is the perfect 'industry is just starting to do this' citation validating the ReSpeaker DoA approach.
- Cost asymmetry is the strongest motivation-chapter argument: incumbents cost $75k-$140k (TUG) or $13.5k (Keenon) — economically impossible for home/eldercare. A sub-$1,000 Pi-based tracked platform targets the segment the market explicitly cannot reach, and the home elderly-care robot market ($1.48B→$6.12B by 2034) grows faster than the hospital segment.
- The MultiCare/Moxi failure (14 robots scrapped, 'annoying', 'in the way', needed escorts) shows the field's failure mode is human-robot interaction and navigation robustness, not payload mechanics. Frame the thesis's contributions as direct answers: always-on ~200 ms 'stop' keyword = instant verbal override when the robot is in the way; DoA 'come here' = summoning without kiosks; noise-robust ASR while driving = no need to chase a touchscreen.
- The application framing writes itself as 'mobile medication courier for the home': existing home dispensers (Hero, MedMinder, Pria) are stationary boxes; existing mobile robots don't dispense at home. A tracked robot with a servo-locked compartment that voice-teaches locations ('bedroom', 'kitchen') and runs scheduled/on-demand medication deliveries occupies an intersection no commercial product holds — and Pria proves voice-commanded dispensing is already an accepted consumer pattern.
- Borrow legitimizing vocabulary from hospital incumbents at hobby scale: TUG's MedEx chain-of-custody and Keenon W3's RFID-locked compartments with per-opening audit logs map to a servo-lidded compartment that only opens on authenticated voice interaction at a taught location, with a simple event log — cheap to implement, and lets the thesis claim conceptual parity with $140k systems.
- Prefer the servo-lidded secure compartment over the RoArm-M2-S for the medical framing: dispensing ('видача ліків') via a locked lid mirrors what real medication robots do (locked drawers, not manipulators — Moxi's arm is famously mostly decorative), is more reliable for a demo, and keeps effort on the approved voice science.
- Anchor the motivation chapter with concrete numbers: hospital logistics robots $1.23B (2025, 10.4% CAGR), hospital pharmacy+logistics robotics $5.44B (2025, 13.3% CAGR), home eldercare robots $1.48B (2025) → $6.12B (2034), plus medication non-adherence/polypharmacy in the elderly as the clinical hook — all 2025-2026 sources.
- Academic positioning is safe: the 2025 systematic review on robot-assisted medication management and 2024-2025 voice-interface-for-assistive-robots work (VoicePilot) show the medical application layer is a recognized, current research direction — so re-framing the application to medication delivery strengthens, not distorts, the approved science on ego-noise-robust voice interaction.

**Sources:**

- https://www.researchandmarkets.com/report/hospital-robot
- https://www.datamintelligence.com/research-report/hospital-robotics-logistics-and-pharmacy-market
- https://www.wiseguyreports.com/reports/hospital-delivery-robot-market
- https://www.cnbc.com/2015/04/30/pricy-robots-tug-hospital-supplies.html
- https://www.roboticsbusinessreview.com/health-medical/blue_collar_delivery_robots_making_gains_in_u-s-_hospitals/
- https://www.azorobotics.com/Article.aspx?ArticleID=725
- https://aethon.com/
- https://www.upstate.edu/news/articles/2022/2022-06-10-robot.php
- http://www.ucsfmissionbayhospitals.org/articles/high-tech-tug-robots-do-heavy-lifting-at-mission-bay.html
- https://www.diligentrobots.com/blog/diligent-robotics-raises-over-30-million-in-series-b-funding-round-to-deploy-collaborative-robots-to-healthcare-systems-across-the-nation
- https://finance.yahoo.com/news/why-serve-robotics-acquiring-hospital-213000945.html
- https://www.diligentrobots.com/press/100-moxi-robots-to-be-in-30-hospitals-by-end-of-23
- https://nurse.org/news/multicare-hospital-moxi-robots-discontinued/
- https://www.wsna.org/news/2026/saying-goodbye-to-moxi-the-ai-powered-robot
- https://www.proofnews.org/moxi/
- https://www.seattlemet.com/health-and-wellness/2023/10/hospital-robots-nurses-health-care-moxi
- https://www.prnewswire.com/news-releases/swisslog-healthcare-and-savioke-introduce-a-new-fully-autonomous-service-robot-asr-to-the-healthcare-industry-300727834.html
- https://www.pharmacytimes.com/view/autonomous-service-robot-could-affect-how-health-care-systems-deliver-medicine
- https://www.healthcarefinancenews.com/news/delivery-robot-poised-create-efficiencies-save-operational-costs-hospitals
- https://www.cnbc.com/2017/08/24/fedex-and-hotels-and-hire-autonomous-delivery-robots.html
- https://www.pudurobotics.com/product/detail/holabot
- https://www.robotlab.com/store/keenon-t10/
- https://www.robotlab.com/industries/healthcare/
- https://thedacare.org/news-and-events/thedacare-deploys-robots-to-enhance-patient-experience-and-support-care-teams/
- https://www.utsouthwestern.edu/ctplus/stories/2023/moxi-robot.html
- https://www.chausa.org/news-and-publications/publications/catholic-health-world/archives/february-15-2023/robots-wheel-their-way-into-staff-support-roles-at-hospitals
- https://herohealth.com/pricing/
- https://www.theseniorlist.com/medication/dispensers/
- https://elderlivinghub.com/reviews/pria-medication-dispenser-review/
- https://www.fiercehealthcare.com/tech/new-robot-offers-home-monitoring-and-medication-dispensing
- https://sanantonioreport.org/xenex-hopes-disinfecting-robots-light-way-to-fewer-hospital-infections/
- https://straitsresearch.com/report/uvd-robots-market
- https://www.intelmarketresearch.com/home-elderly-care-robot-market-40692
- https://pubmed.ncbi.nlm.nih.gov/40685794/
- https://arxiv.org/pdf/2404.04066
- https://pmc.ncbi.nlm.nih.gov/articles/PMC11628269/


### home-medication

Medication non-adherence is one of the best-quantified problems in health care: WHO's canonical figure is that only ~50% of patients with chronic conditions take medicines as prescribed, and US estimates put the cost at $258-290B annually (some estimates exceed $500B in avoidable care), ~125,000 deaths per year, and €125B in avoidable direct costs in Europe. Polypharmacy makes it worse: a 2024 JAMA Internal Medicine analysis found 42% of US adults 65+ take five or more medications (nearly double the 24% of 2000), with an 88% higher risk of drug-related hospitalization. The commercial answer is the smart pill dispenser market ($2.6-3.15B in 2025, forecast $3.9-5.5B by 2030 at 8-12% CAGR): Hero ($99.99 initiation + $29.99-59.99/mo subscription), MedMinder ($125/mo with locked-compartment models), MedaCube ($1,999 one-time), and Philips' enterprise "spencer" dispenser after the Philips Lifeline home dispenser was discontinued. Critically, the two voice-first dispensers both died as products: Pillo Health (the "Pillo" robot) was acquired by Stanley Black & Decker, whose Pria voice/camera dispenser was orphaned when SBD divested its entire healthcare business (announced Dec 2021, closed 2022), and the Pria brand now sits with Best Buy Health listed as "out of stock" — death by corporate strategy, not by rejection of voice interaction. In fact, voice-first eldercare interaction demonstrably works: ElliQ ($249 + $29.99-39.99/mo) survived, expanded via US state aging-agency programs, and a 2025 Gerontologist meta-analysis (19 studies, n=1,083) found significant loneliness reduction (effect size -0.59). The fundamental, explicitly documented limitation of every surviving dispenser is that it is stationary — reviews and even patent literature state the design paradigm assumes "you will be sitting at home when it is time to take your medication," and that patients must come to the device, which fails exactly for the mobility-impaired users who need it most. That gap matters because 1 in 4 US adults 65+ falls yearly (43,020 preventable fall deaths in 2024), and falls double the odds of new ADL/IADL limitations. Labrador Systems' Retriever robot ($1,500 + $99/mo) validates the "bring items to the person" concept commercially but is a generic cart without medication logic or robust voice control, and 2025 systematic reviews (e.g., Expert Rev Pharmacoecon Outcomes Res) confirm robot-assisted home medication management is an active, under-populated research area. Demographics amplify the case: 22.0% of the EU population was 65+ in 2025 (heading to ~30% by 2050, old-age dependency ratio 56.7%), while Ukraine is even more acute — about 25% of Ukrainians are 60+, war has pushed registered disability up by ~300,000 people to 7.4% of the population, amputations are estimated near 100,000 since 2022, and veterans plus families needing special support may reach 15% of the population (4-5M people); older people account for a third of civilian war deaths. This combination — a giant adherence problem, stationary incumbents, a proven-but-orphaned voice modality, and a uniquely Ukrainian mobility-impairment surge — gives the thesis a clean application story: a low-cost mobile robot that brings medication to the person on voice command, where the approved ego-noise-robust speech science is precisely the capability stationary dispensers never needed and mobile ones cannot ship without.

**Key facts:**

- WHO figure: only ~50% of patients with chronic diseases in developed countries adhere to long-term therapy (original WHO 2003 report, still the standard citation; CDC MMWR repeats it)
- US cost of non-adherence: $258-290B/year (up to $500B+ in avoidable healthcare costs per some estimates); ~125,000 deaths/year; Europe: ~€125B/year avoidable direct costs
- Polypharmacy: 42% of US adults 65+ take 5+ prescription drugs (JAMA Internal Medicine 2024; up from 24% in 2000), 12% take 10+; 5+ meds = 88% higher risk of drug-related hospitalization
- Smart pill dispenser market: $2.646B (2025) to $3.901B (2030) at 8.08% CAGR (Knowledge Sourcing); alternative estimate $3.15B (2025) to $5.54B (2030) at 11.9% CAGR
- Hero Health (alive, 2026): $99.99 initiation + subscription $29.99/mo (12-mo prepaid), $44.99/mo (12-mo commitment), $59.99/mo (no commitment); ~$2,700 over 5 years
- MedMinder (alive): $125/mo subscription, 28-compartment tray, locked-compartment ('Maya' locked) models marketed as a safety feature; ~$7,500 over 5 years
- MedaCube: $1,999 one-time purchase (cheapest 5-year total cost among major dispensers)
- Philips: original Lifeline Medication Dispenser discontinued; replaced by enterprise-grade 'spencer' dispenser (Philips Medication Adherence Solution) sold B2B, not consumer
- Voice-enabled dispensers did NOT survive as products: Pillo Health (Pillo robot, launched 2019) acquired by Stanley Black & Decker 2020; SBD announced divestiture of its entire healthcare business Dec 2021 (closed 2022), orphaning Pria by BLACK+DECKER; Pria brand now under Best Buy Health, device listed 'Out of Stock' (okpria.com, 2026)
- Counter-example that voice works: ElliQ (Intuition Robotics) survived — $249 device + $39.99/mo (or $29.99/mo annual); deployed via New York State Office for the Aging and other state programs; 2025 Gerontologist meta-analysis (19 studies, n=1,083) found significant loneliness reduction, effect size -0.59
- Documented core limitation of all dispensers: they are stationary — 'the basic paradigm on which all these products are based is that you will be sitting at home when it is time to take your medication' (Tech-enhanced Life evaluations); patent literature (US10555873) explicitly cites stationary dispensers limiting patient mobility and causing missed/mistimed doses
- Labrador Systems 'Retriever' assistive delivery robot: $1,500 upfront + $99/mo, carries 25 lb, targets mobility-impaired users; validates bring-to-person concept but has no medication management or noise-robust voice science
- Falls: 1 in 4 US adults 65+ (14M+) fall each year; 43,020 preventable fall deaths among 65+ in 2024 (NSC); a fall doubles odds of new ADL/IADL limitation next year
- EU aging (Eurostat): 65+ share was 22.0% of EU population in 2025 (+2.9 pp in 10 years); projected ~30% by 2050; old-age dependency ratio projected 56.7% by 2050; 85+ share to double from 3% to 6% by 2050
- Ukraine: ~25% of population aged 60+; 65+ share ~19% (2024); registered persons with disabilities rose by ~300,000 (to 7.4% of population) in 18 months of full-scale war; ~100,000 amputations recorded by mid-2024 (unofficial estimates); veterans + family members needing special support may reach 15% of population (4-5M people); older people are ~24% of population but ~33% of direct war deaths
- Academic gap confirmation: 2025 mixed-method systematic review 'Robot-assisted medication management in home care and long-term care settings' (Expert Rev Pharmacoecon Outcomes Res 25(8), PubMed 40685794) — field active but sparse; elderly care is ~39.4% of the assistive healthcare robot application market

**Implications for the thesis:**

- The mobility gap is the wedge: every surviving commercial dispenser (Hero, MedMinder, MedaCube, spencer) is stationary, and this limitation is documented in reviews and patent prior art — frame the thesis application as 'the dispenser that comes to the patient', a category no incumbent occupies, rather than competing on dispensing mechanics.
- The failure of Pillo/Pria should be told as a corporate-divestiture story, not a voice-failure story: Stanley Black & Decker exited all healthcare in 2022, orphaning the product; ElliQ's survival and measured outcomes prove voice-first eldercare interaction is viable — this defends keeping voice absolutely central to the application.
- The approved science becomes the enabling technology, not an add-on: stationary voice dispensers never had ego-noise because they have no motors; the moment medication delivery becomes mobile, motor noise corrupts the microphone exactly when commands matter ('stop' near a frail user, 'come here' from a bed) — this is the cleanest possible motivation bridge from the medical application to ego-noise-robust ASR, keyword spotting, and DoA localization without changing any thesis science.
- Existing thesis features map one-to-one onto the medical scenario with zero science changes: DoA 'come here' = patient summons medication to their location; ~200 ms always-on 'stop' = safety around elderly/fall-risk users; voice-taught named locations = 'bedroom', 'kitchen', 'grandmother's chair' delivery waypoints; courier missions = scheduled med rounds; the servo-lidded secure compartment mirrors MedMinder's locked-compartment safety feature and is cheaper and lower-risk than the RoArm-M2-S arm for the medical demo.
- Motivation chapter has strong citable numbers: WHO ~50% adherence, US $258-290B and 125,000 deaths/year, EU €125B, 42% of 65+ on 5+ meds (JAMA 2024), EU 65+ share 22% heading to ~30% by 2050 — all recent, authoritative, and thesis-committee-friendly.
- The Ukrainian angle is unusually strong and locally defensible: ~25% of the population is 60+, war-driven disability up 300,000 (7.4% of population), ~100,000 amputations, up to 15% of the population expected to be veterans/families needing support — home medication delivery for mobility-impaired users is not an imported Western scenario but a national rehabilitation need, valuable for defense narrative and any Ukrainian grant framing.
- Price positioning is credible: incumbents charge $250-2,000 hardware plus $30-125/month, and Labrador's delivery robot costs $1,500 + $99/mo; a sub-$500 BOM Raspberry Pi tracked platform sits comfortably inside the demonstrated willingness-to-pay envelope, supporting the 'low-cost' claim in the thesis title.
- Position the robot as a research prototype demonstrating the application layer, not a medical device: avoid claims of certified dispensing accuracy or clinical adherence outcomes (regulatory territory); cite the 2025 systematic review (PubMed 40685794) to show robot-assisted home medication management is an acknowledged open research area the thesis contributes to.
- Prefer 'підвезення ліків' (delivery to the person) over 'видача ліків' (dispensing) as the primary framing: delivery is where stationary incumbents structurally cannot follow and where the mobile-robot voice science is indispensable; dispensing can remain a secondary feature via the secure lidded compartment.

**Sources:**

- https://www.cdc.gov/mmwr/volumes/66/wr/mm6645a2.htm
- https://physicians.dukehealth.org/articles/medication-nonadherence-increases-health-costs-hospital-readmissions
- https://acarepro.abbott.com/articles/general-topics/tackling-medication-adherence/
- https://jamanetwork.com/journals/jama/fullarticle/2821721
- https://www.aamc.org/news/problem-polypharmacy
- https://www.knowledge-sourcing.com/report/global-smart-pill-dispenser-market
- https://www.openpr.com/news/4575644/smart-pill-dispenser-market-analysis-highlights-growth-to-5-54
- https://herohealth.com/pricing/
- https://www.theseniorlist.com/medication/dispensers/hero/
- https://www.theseniorlist.com/medication/dispensers/
- https://shop.medminder.com/product/medminder-pillbox-monthly-monitoring-fee/
- https://www.techenhancedlife.com/citizen-research/automatic-pill-dispenser-evaluations
- https://www.lifeline.philips.com/business/medication-management-solutions.html
- https://voicebot.ai/2019/10/18/pillo-health-launches-pill-dispensing-robot-companion/
- https://www.fiercehealthcare.com/tech/new-robot-offers-home-monitoring-and-medication-dispensing
- https://www.sec.gov/Archives/edgar/data/93556/000009355622000012/ex991q42021.htm
- https://www.okpria.com/
- https://www.crunchbase.com/organization/pillo-health
- https://www.theseniorlist.com/aging-in-place/elliq/
- https://www.intuitionrobotics.com/post/announcement-commercial-availability-of-elliq
- https://labradorsystems.com/reserve/
- https://techcrunch.com/2022/01/04/labrador-set-to-deliver-a-robotic-helping-hand-to-homes-in-2023
- https://www.cdc.gov/falls/data-research/facts-stats/index.html
- https://injuryfacts.nsc.org/home-and-community/safety-topics/older-adult-falls/
- https://ec.europa.eu/eurostat/statistics-explained/index.php?title=Population_structure_and_ageing
- https://ec.europa.eu/eurostat/statistics-explained/index.php?title=Population_projections_in_the_EU
- https://www.petitsfreres.org/en/the-impact-of-the-war-in-ukraine-on-the-elderly/
- https://www.statista.com/statistics/296573/age-structure-in-ukraine/
- https://hfu.org/ukraine-amputation-crisis-rehabilitation-shortage/
- https://novaukraine.org/ukraines-amputee-numbers-surge/
- https://documents1.worldbank.org/curated/en/099032824073057091/pdf/P181236-d6feb077-28cd-456c-a506-92390987152a.pdf
- https://pubmed.ncbi.nlm.nih.gov/40685794/
- https://www.tandfonline.com/doi/full/10.1080/14737167.2025.2537190
- https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10555873


### eldercare-robots

The 2024-2026 assistive-robot landscape splits into three camps, none of which combines mobility + medication + robust on-robot voice. (1) Voice-first companions: ElliQ (Intuition Robotics) is the proven leader — a stationary tabletop companion deployed by the New York State Office for the Aging to 800+ seniors since 2022, with 2025 data showing 4.6/5 satisfaction, 94% reporting reduced loneliness, and some users interacting 30+ times/day; medication reminders are a core function, but ElliQ cannot move or carry anything. Mabu (Catalia Health), a voice-based medication-adherence tabletop robot backed by Pfizer, has gone quiet since ~2021. (2) Mobile item-fetching robots: Labrador Systems' Retriever ($1,500 + $99/month) brings items up to 25 lb to preset "bus stops" and is commanded via app, touchscreen, Bluetooth button, or Alexa voice — i.e., voice is outsourced to an external Amazon Echo cloud stack, not far-field on-robot recognition; deployments remain limited to pilot organizations in senior living, with little news since 2023. F&P Robotics' Lio (Switzerland/Germany nursing homes) and Aeolus Aeo (Japanese nursing homes since 2018, delivers food and medicine, voice-controlled, rental-only) are expensive arm-equipped institutional platforms. (3) Stationary medication robots: Evondos/Medido dominate Nordic home care (23% of home-care clients in Finland's Siun Sote region use one) and Pria by Black+Decker was a voice-activated 28-dose dispenser — all stationary; the patient must come to the machine. The accessibility literature (2024-2025) strongly documents voice as the preferred/necessary interface for elderly users with vision, dexterity, or mobility limitations, and AARP finds about half of adults 50+ use or want voice assistants. Medication nonadherence supplies powerful motivation numbers: ~125,000 US deaths/year, ~10% of hospitalizations, $100-300B annual cost, and adults 60+ consume ~50% of dispensed prescriptions; a July 2025 systematic review of robot-assisted medication management explicitly calls for more research and user-centered design. The eldercare assistive robot market is estimated at $3.14B (2025), growing ~12.5% CAGR toward $10B+ by 2035. The unclaimed intersection — a low-cost mobile robot that brings/dispenses medication on far-field voice command robust to its own motor noise — is exactly where this thesis sits.

**Key facts:**

- ElliQ (Intuition Robotics): stationary voice-first companion; NYSOFA deployment since May 2022 to 800+ older New Yorkers; initial report claimed 95% loneliness reduction (2023); 2025 data: 4.6/5 customer satisfaction, 94% feel less lonely, 97% feel better overall, 79% more connected; some users interact 30+ times/day, 6 days/week; NYSOFA published a project update in Feb 2026 (program still running)
- ElliQ pricing 2025: ~$249 device + subscription $29.99-$59/month depending on plan (annual $359.88-$588); medication reminders are a built-in function; ElliQ was showcased again at CES 2025
- Labrador Systems Retriever: mobile assistive robot, 25 lb (11 kg) payload, auto height adjustment, navigates to preset 'bus stops'; price $1,500 upfront + $99/month subscription; commanded via smartphone app, touchscreen, Bluetooth button, or Alexa voice through an Amazon Echo (Alexa Fund is an investor) — voice runs on external cloud smart-speaker stack, not on-robot far-field ASR
- Labrador first customers (2022-2023): On Lok PACE, Masonic Homes of California, Eskaton, Presbyterian Villages of Michigan, Nationwide Insurance pilots; public news coverage largely stops after CES 2023 — still not a mass-market consumer product as of 2026
- F&P Robotics Lio (Switzerland): arm-equipped care robot deployed in multiple nursing homes in Germany and Switzerland; voice recognition + NLP with ChatGPT/LLM integration ('LioGPT', 2024); delivers items to patients; used at Hannover Medical School for nursing training; institutional price class (not consumer)
- Mabu (Catalia Health): 12-inch stationary tabletop robot using voice-based AI conversations for medication adherence in chronic illness (CHF, RA, kidney disease); Pfizer collaboration; raised $2.5M for adherence work; no substantive news after ~2021 — effectively stalled, showing tabletop adherence robots did not scale
- Aeolus Aeo (Japan): dual-arm humanoid in Japanese nursing homes since 2018; delivers food and medicine to residents; supports voice control; rented as robot-as-a-service, price undisclosed; showcased at CES 2023
- Pria by Black+Decker (with Pillo Health, launched 2019): voice-activated stationary countertop robot dispensing up to 28 scheduled medication doses, two-way video, caregiver alerts; faded from the market after ~2021 — validates voice+medication concept but was immobile
- Evondos (Finland) / Medido: automated home-care medication dispensing robots; in Finland's Siun Sote region 23% of home-care clients use an Evondos robot; used by hundreds of healthcare organizations across Nordics/Europe; Evondos and Medido merged to expand in Europe; all devices stationary — patient must walk to the dispenser
- Medication nonadherence stats (US): ~125,000 deaths annually; ~10% of hospitalizations; direct cost ~$100B/year, up to $300B in avoidable spending; adults 60+ consume ~50% of dispensed prescription drugs; 10-40% of community-dwelling older adults report cost-related nonadherence (CDC/PubMed)
- Robot-assisted medication management: mixed-method systematic review published July 2025 (PubMed 40685794) covering home care and long-term care concludes adoption depends on training, ethical safeguards, and user-centered design, and calls for further research — direct academic hook for the thesis
- Voice accessibility evidence 2024-2025: MDPI 12-week Echo Show 10 study with 32 adults 55+; Journal of Gerontological Nursing 2025 study of low-income older adults found hands-free voice interaction valued specifically by users with mobility disabilities, vision impairment, or dexterity issues, while small physical buttons were a barrier; Wiley 2024 rapid review: VUIs do not rely on vision or touch, enabling independent living for the disability community
- AARP Tech Trends 2025-2026: about half of adults 50+ currently use or are interested in a voice personal assistant (Siri/Alexa); smart-home device ownership among 50+ rose from 10% (2019) to 27% (2025); voice assistants and health-focused AI are among the most appealing AI categories for older adults
- Market size: eldercare assistive robot market ~$3.14B in 2025, projected $3.56B in 2026 and >$10B by 2035 (~12.5% CAGR); SoftBank Pepper used in ~500 Japanese elder-care homes; Paro therapy seal costs ~¥400,000 (~$3,800)
- CES 2025 eldercare robots: ElliQ (medication reminders), Tombot 'Jenny' robotic dog for dementia patients, SHINSE Delta Tech 'Lemmy' AI assistant for elderly (exercise, telehealth, emergency calls), Roborock Saros Z70 (arm that picks up objects) — eldercare remains a headline robotics category

**Implications for the thesis:**

- Clear literature gap for the thesis to claim: no surveyed system combines (a) mobile navigation to the person, (b) medication carrying/dispensing, and (c) far-field on-robot voice control that works while the robot's own motors run. Labrador (mobile) outsources voice to an Amazon Echo in the room; ElliQ/Mabu/Pria/Evondos (voice or medication) are stationary. The approved science — ego-noise-robust ASR, always-on 'stop' KWS, DoA localization — is precisely the missing piece that lets voice move onto a cheap mobile base.
- The medication application is academically timely: the July 2025 systematic review on robot-assisted medication management explicitly calls for more research and user-centered design, and Evondos' 23% penetration of Finnish home-care clients proves institutional demand for automated home medication management — cite both in the motivation chapter.
- Motivation chapter numbers are strong and citable: 125,000 deaths/year and $100-300B cost of nonadherence, 10% of hospitalizations, elderly consuming 50% of prescriptions — plus Ukraine-specific framing potential (wartime strain on home care, veterans with mobility impairment).
- The accessibility argument for voice-as-THE-interface is well documented (2024-2025 peer-reviewed studies + AARP data): elderly users with low vision, tremor/dexterity limits, or low mobility cannot rely on apps/touchscreens, and hands-free voice is the interface they value most. This justifies keeping voice absolutely central rather than treating it as a gimmick — and the 'come here' DoA feature maps directly onto the documented need of low-mobility users to summon items to them (Labrador's core value proposition, at 1/10th the cost).
- Price positioning writes itself: Labrador Retriever = $1,500 + $99/month; Lio and Aeo = institutional rental class; ElliQ = $249 + ~$40-59/month and cannot carry anything. A sub-$500 BOM tracked platform doing voice-commanded medication delivery is a defensible 'low-cost' contribution claim, especially for aging-in-place markets and lower-income health systems like Ukraine's.
- Demo narrative maps 1:1 onto validated commercial patterns: voice-taught named locations = Labrador's 'bus stops' (validated concept, but taught by voice instead of an app — the accessibility improvement); courier missions = scheduled medication rounds; the servo-lidded secure compartment mirrors Evondos' controlled-dispensing model (lid opens only at the scheduled dose or on authenticated request), which differentiates 'видача ліків' from a plain courier task and adds a safety argument.
- The failures are as useful as the successes: Mabu (stalled after Pfizer pilots) and Pria (faded after 2021) show stationary tabletop medication robots did not sustain a market, while mobile Labrador struggled to ship at scale partly due to cost — supporting the thesis claim that low cost plus mobility plus robust voice is the configuration worth researching.
- Safety-critical always-on 'stop' KWS (~200 ms) gains an eldercare justification: a robot maneuvering around a frail person or a walker must be instantly voice-stoppable even at full motor noise — none of the surveyed commercial systems advertises such a capability, so it can be framed as both a scientific and a care-safety contribution.
- Keep claims honest in the thesis: ElliQ's 95%-loneliness-reduction and 94%-less-lonely figures are vendor/agency self-reports, not RCTs — cite them as deployment evidence of elderly acceptance of voice-first robots, not as clinical proof; the HBS case and NYSOFA 2026 project update are the most citable sources.

**Sources:**

- https://www.therobotreport.com/nysofa-combats-aging-adult-loneliness-with-elliq-robot/
- https://aging.ny.gov/news/nysofas-rollout-ai-companion-robot-elliq-shows-95-reduction-loneliness
- https://aging.ny.gov/system/files/documents/2026/02/nysofa-elliq-project-update-2026.pdf
- https://www.mcknightsseniorliving.com/news/exceeding-expectations-robot-elliq-speaks-for-lonely-seniors/
- https://www.hbs.edu/faculty/Pages/item.aspx?num=66921
- https://elliq.com/collections/all
- https://www.prnewswire.com/news-releases/labrador-systems-introduces-a-new-generation-of-assistive-robots-to-help-individuals-live-more-independently-301453169.html
- https://labradorsystems.com/
- https://labradorsystems.com/products/
- https://developer.amazon.com/en-US/blogs/alexa/device-makers/2022/01/ces-alexa-fund-labrador-systems
- https://www.robotics247.com/article/labrador_systems_announces_first_customers_of_its_home_assisting_robot
- https://www.fp-robotics.com/products/lio/
- https://www.fp-robotics.com/blog/2024/11/19/revolutionizing-healthcare-meet-lio-the-multifunctional-assistance-robot/
- https://pmc.ncbi.nlm.nih.gov/articles/PMC10720664/
- https://www.mobihealthnews.com/news/catalia-health-gets-25m-improve-medication-adherence-social-robot
- https://www.pfizer.com/news/press-release/press-release-detail/catalia-health-and-pfizer-collaborate-better-understand
- https://www.robotics247.com/article/aeolus_debuts_aeo_dual_arm_humanoid_robot_ces_2023
- https://gagadget.com/en/205365-aeolus-robotics-unveils-aeo-work-for-caring-for-the-elderly/
- https://www.prnewswire.com/news-releases/blackdecker-launches-pria-a-new-medication-delivery-device-to-help-americans-maintain-independence-at-home-300919219.html
- https://voicebot.ai/2019/10/18/pillo-health-launches-pill-dispensing-robot-companion/
- https://www.evondos.com/news/evondos-anna-siun-sote
- https://www.evondos.com/news/press-releases/evondos-and-medido-join-forces-to-improve-home-care-in-europe.html
- https://pubmed.ncbi.nlm.nih.gov/40685794/
- https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10693699/
- https://www.pharmacytimes.com/view/medication-nonadherence-in-older-adults-patient-engagement-solutions-and-pharmacist-impact
- https://www.cdc.gov/pcd/issues/2018/18_0190.htm
- https://www.mdpi.com/2673-6470/5/1/4
- https://journals.healio.com/doi/10.3928/00989134-20250603-03
- https://onlinelibrary.wiley.com/doi/10.1155/2024/6494944
- https://www.aarp.org/pri/topics/technology/internet-media-devices/2025-technology-trends-older-adults/
- https://www.aarp.org/pri/topics/technology/internet-media-devices/2026-technology-trends-older-adults/
- https://www.icthealth.org/news/7-robots-for-health-and-care-from-ces-2025
- https://www.technologyreview.com/2023/01/09/1065135/japan-automating-eldercare-robots/
- https://blog.robozaps.com/b/humanoid-robots-in-elderly-care


### academic-niche

The academic and commercial landscape splits into four clusters, none of which occupies this thesis's niche. (1) Commercial home medication robots are static countertop dispensers: Evondos/Medido dominates Nordic home care (20,000+ clients, 600+ care organizations, 99% claimed adherence) and Pria ($750 + $10/mo) adds a voice assistant, but none of them moves — a bedridden or low-mobility user must come to the device. (2) Hospital delivery AMRs (Aethon TUG in 500+ hospitals, Diligent Moxi with 1.25M deliveries and Moxi 2.0 announced Oct 2025) are mobile and mature but cost tens of thousands of dollars, target clinical logistics, and are not voice-first; the hospital delivery robot market is ~$1.5B (2025) growing to ~$5B by 2035. (3) Academic low-cost prototypes of voice/medication delivery robots exist but are technically shallow: the closest published system (Frontiers in Robotics & AI 2021, Turtlebot2 + webcam mics + DeepSpeech/Kaldi) achieved only 75% first-pass command accuracy for native speakers (36–44% for masked non-native speakers) and never addressed the robot's own motor noise; MediTrack (2025) uses IR line-following, and the 2025 AIP pill-dispenser robot uses push-buttons, not robust speech. (4) The ego-noise literature (Ince/Nakadai Interspeech 2010–2014 template subtraction, 2022 Labanotation-template subtraction, 2023 SCM+MVDR arXiv:2303.00829) is an established but small niche that has never been applied to a medication/eldercare delivery scenario, and deep-learning ego-noise methods are known to generalize poorly to unseen acoustic scenes — favoring the thesis's PWM-keyed model-based approach. Elderly-speech ASR research strongly motivates the application framing: WER on long-term-care interview speech was 48.3% off-the-shelf and still 22–24% after fine-tuning (JAMIA 2023), Whisper scores ~38–40% WER on dysarthric corpora versus 2.7% on LibriSpeech clean, and a 2024–25 ACM TACCESS month-long in-home study found frequent recognition/intent errors for older adults — which justifies confirmation dialogs, a constrained command grammar, and an always-on ~200 ms "stop" safety keyword. Speaker verification for medication access appears in US patents (e.g., US 11173097) and hospital biometric-authentication practice but is essentially absent from academic low-cost mobile robots operating under ego-noise, making a lightweight voice-gated locked compartment a defensible add-on. Medication-adherence economics give a solid motivation chapter: ~50% adherence for chronic medication, $100–300B/year US cost, ~125,000 deaths/year, and ~10% of elderly hospital admissions avoidable with better adherence. The Ukrainian wartime context is unusually strong: ~10M Ukrainians are over 60 (a quarter of the population), 51% of over-70s now live alone, 65% of older Ukrainians live in poor conditions, and the war has drained the professional caregiver workforce. A 2025 mixed-method systematic review of medication-management robots in home/long-term care (Maleki et al.) confirms the field is promising but immature, emphasizing user-centered design, training, and ethical safeguards rather than settled technology. Verdict: the thesis can credibly claim novelty for "low-cost mobile medication courier with ego-noise-robust far-field voice interaction, safety keyword spotting, and acoustic user localization" as a system-level contribution, because every neighboring work lacks at least two of these elements; it must not claim novelty for medication dispensing per se or for clinical outcomes.

**Key facts:**

- Evondos/Medido (merged group, Nordics + Netherlands): 20,000+ home-care clients, 600+ care organizations as customers, 99% claimed medication adherence, 800,000+ caregiver working days saved — but all devices are static countertop dispensers with no mobility and no voice-first control
- Pria by Black+Decker/Pillo Health: static voice-assistant pill dispenser, 28-dose capacity, priced $750 + $10/month subscription ($600 intro offer); Hero smart dispenser: $29.99/month subscription with child-safe locking compartment
- Hospital delivery AMRs: Aethon TUG deployed in 500+ hospitals; Diligent Robotics Moxi surpassed 1.25M deliveries with Moxi 2.0 announced Oct 2025; hospital delivery robot market ~$1.5B in 2025, projected ~$5B by 2035 (CAGR ~13.1%)
- Closest academic competitor (Frontiers in Robotics & AI, 2021, 'Speech Interaction to Control a Hands-Free Delivery Robot'): Turtlebot2 + Raspberry Pi 3 + Logitech C920 webcam mics, DeepSpeech vs Kaldi/Vosk, 75.0% first-pass command accuracy for native speakers, dropping to 36–44% for masked non-native speakers, ego-noise NOT addressed at all
- Other low-cost prototypes are technically shallow: MediTrack (2025) uses infrared line-following + ultrasonic obstacle detection; AIP Conf. Proc. pill-dispenser robot (2025) uses Arduino with push-button input; Georgia Tech system (Emeli) used a Turtlebot docking with a stationary dispenser and smartphone alerts
- Ego-noise research is an established but narrow niche — template subtraction (Ince et al., Interspeech 2010; IEEE 2014), Labanotation-template subtraction (IEEJ Trans. 2022), spatial covariance + MVDR (arXiv:2303.00829, 2023) — and has NEVER been applied to a medication/eldercare delivery application; DNN ego-noise methods are reported to generalize poorly to unseen acoustic scenes
- Elderly ASR difficulty: off-the-shelf ASR hit 48.3% WER on long-term-care interview speech, reduced to 24.3% average (22.1% median) only after fine-tuning (JAMIA 2023); age-related voice degradation begins ~age 60; Whisper achieves ~38% WER (TORGO) and ~40% (UASpeech) on dysarthric speech vs 2.7% on LibriSpeech test-clean
- ACM TACCESS month-long in-home study (2024–25) of older adults with Amazon Echo Dot found frequent intent-recognition errors as a primary usability barrier — supporting confirmation dialogs and constrained grammars in the application design
- Voice biometrics for medication access exists mainly as patents (e.g., US 11173097 'secure medication dispensing, monitoring, and control'; US 12249411 prescription dispensing) and hospital biometric-authentication practice; no published academic low-cost mobile robot performs speaker verification for dispensing under motor ego-noise
- Medication adherence economics: ~50% adherence to chronic medication; US nonadherence cost estimated $100–300B/year; ~125,000 deaths/year attributed; ~10% of elderly hospital admissions potentially avoidable; adults 65+ show ~30% lower adherence driven by forgetfulness and polypharmacy
- Ukraine motivation: ~9.5–10M people over 60 (~25% of population); 51% of over-70s live alone separated from family; 65% of older Ukrainians live in poor conditions; 12.7M people (36% of population) need humanitarian assistance in 2025; wartime exodus of caregivers created acute home-care staffing shortage (HelpAge, UNOCHA, VoxUkraine)
- Maleki et al. 2025 mixed-method systematic review of medication-management robots in home/long-term care (Expert Rev. Pharmacoecon. Outcomes Res. 25(8)): MMRs promising for safety and independence but adoption hinges on structured training, ethical safeguards, and user-centered design — field is immature, no dominant academic design
- Safety voice-stop is component-mature but not integrated: 2025 robotics work demonstrates 'STOP' deactivation-word emergency stop; commercial on-device KWS (Picovoice Porcupine, ~95%-accuracy CNN+MFCC wake words) runs on Raspberry Pi-class hardware; ReSpeaker + Picovoice integration is documented by Seeed — no medication-delivery robot publishes an always-on safety-stop KWS evaluated under ego-noise

**Implications for the thesis:**

- The novelty claim is defensible but must be worded as an intersection, not an invention: 'first low-cost mobile medication courier evaluated with ego-noise-robust far-field ASR, always-on safety-stop KWS, and acoustic user localization' — every neighboring work (Evondos/Pria static dispensers, TUG/Moxi hospital AMRs, Turtlebot voice-delivery prototypes) lacks at least two of these three elements; do NOT claim novelty for medication dispensing, mobile delivery, or voice control individually.
- Use the Frontiers 2021 Turtlebot2 paper as the named head-to-head baseline in the related-work chapter: same class of hardware (Raspberry Pi, on-robot cheap mics), 75% stationary command accuracy, ego-noise explicitly unhandled — the thesis's central experiment (recognition accuracy while motors run, with vs without PWM-keyed subtraction) directly attacks that gap and gives an easy quantitative win narrative.
- The medication framing strengthens rather than threatens the approved science: elderly WER numbers (22–48% even after fine-tuning, ~38–40% Whisper on impaired speech) justify a constrained command grammar, mandatory confirmation dialogs, and the ~200 ms safety-stop keyword as safety-critical design decisions, all of which are already in the approved scope.
- Position against static dispensers (Evondos 20,000 clients, Pria $750) with a 'last 10 meters' argument: static devices assume the user can walk to the kitchen; a voice-called mobile courier serves low-mobility users — and the DoA 'come here' feature becomes clinically meaningful (user who cannot walk summons the robot by voice alone, no smartphone), differentiating from Georgia Tech's smartphone-alert design.
- Price positioning is a strong selling point for the motivation chapter: thesis BOM (~$400–600 with RoArm-M2-S) vs Pria $750 static, Hero $360/year subscription, hospital AMRs at 5-6 figures — cite the $1.5B→$5B hospital delivery robot market and $100–300B US nonadherence cost as economic context.
- The Ukrainian wartime eldercare data (51% of over-70s living alone, caregiver exodus, 10M people 60+) gives the motivation chapter a locally grounded, reviewer-proof rationale that few Western theses can match — lead with it rather than generic global-aging boilerplate.
- Prefer the servo-locked secure compartment over the arm for the medical framing: child-safe/locked storage mirrors commercial practice (Hero's locking compartment, secure-dispensing patents) and enables an optional lightweight speaker-verification demo ('compartment opens only for enrolled voice'), which the literature shows exists in patents but not in academic mobile robots — a cheap incremental-novelty chapter; keep full verification-under-ego-noise as future work if time runs short.
- Frame all evaluation as technical feasibility + assistive-technology usability, never clinical efficacy: the 2025 Maleki systematic review shows the field expects user-centered design and safeguards, and claiming adherence/health outcomes without a clinical trial would be indefensible in a master's defense.
- The demo narrative writes itself from existing scope: voice-taught named locations ('this is the kitchen', 'this is grandma's chair') → scheduled or on-demand courier mission ('bring the evening pills to grandma') → DoA-based 'come here' summoning → voice-confirmed, optionally voice-verified compartment opening → always-armed 'stop' — every step exercises an approved scientific component while reading as a medical application.

**Sources:**

- https://pubmed.ncbi.nlm.nih.gov/40685794/
- https://www.tandfonline.com/doi/full/10.1080/14737167.2025.2537190
- https://www.frontiersin.org/articles/10.3389/frobt.2021.612750/full
- https://dl.acm.org/doi/fullHtml/10.1145/3531028.3531051
- https://repository.gatech.edu/server/api/core/bitstreams/af1e91ab-48a6-48d9-b22a-99b07501eef8/content
- https://www.researchgate.net/publication/405463770_MediTrack_An_Automated_Medication_Delivery_Robot_for_Elderly_and_Visually_Impaired_Individuals
- https://pubs.aip.org/aip/acp/article-abstract/3361/1/050073/3372097/Pill-dispenser-robot-for-elderly-or-disabled
- https://academic.oup.com/jamia/article/30/3/411/6887254
- https://pmc.ncbi.nlm.nih.gov/articles/PMC9933064/
- https://www.research.ed.ac.uk/en/publications/automatic-speech-recognition-for-ageing-voices/
- https://arxiv.org/pdf/2508.08027
- https://dl.acm.org/doi/10.1145/3796236
- https://arxiv.org/abs/2303.00829
- https://onlinelibrary.wiley.com/doi/abs/10.1002/tee.23523
- https://www.isca-archive.org/interspeech_2010/ince10_interspeech.html
- https://ieeexplore.ieee.org/document/6936701/
- https://www.evondos.com/news/press-releases/evondos-and-medido-join-forces-to-improve-home-care-in-europe.html
- https://medido.com/en/blog/evondos-medido-join-forces-to-improve-homecare
- https://voicebot.ai/2019/10/18/pillo-health-launches-pill-dispensing-robot-companion/
- https://herohealth.com/
- https://www.theseniorlist.com/medication/dispensers/
- https://www.wiseguyreports.com/reports/hospital-delivery-robot-market
- https://medicalbuyer.co.in/hospital-logistics-and-delivery-robots-market-to-cross-usd-6993m/
- https://www.dialoghealth.com/post/patient-adherence-statistics
- https://pmc.ncbi.nlm.nih.gov/articles/PMC11993143/
- https://www.cdc.gov/mmwr/volumes/66/wr/mm6645a2.htm
- https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11173097
- https://www.unocha.org/publications/report/ukraine/essential-health-care-older-people-affected-war-ukraine
- https://www.helpage.org/what-we-do/humanitarian-action/supporting-older-people-in-ukraine/
- https://voxukraine.org/en/the-reality-of-home-based-care-in-ukraine-findings-from-a-new-study
- https://onlinelibrary.wiley.com/doi/10.1111/exsy.70112
- https://picovoice.ai/products/voice/wake-word/
- https://wiki.seeedstudio.com/respeaker_flex_picovoice_nlu_keyword_spotting/
- https://www.mdpi.com/2076-3417/15/17/9354


### regulatory-framing

The regulatory line the thesis must respect is "intended purpose": under EU MDR 2017/745 (and Ukraine's MDD-mirroring Technical Regulation No. 753), a product becomes a medical device only if its manufacturer assigns it a medical purpose (prevention, monitoring, treatment), so a robot framed as an assistive logistics aid that transports caregiver-prepared, sealed medication containers is not a medical device, while one that schedules, doses, or releases medication on its own crosses the line. MDCG 2019-11 confirms the software side: a simple medication reminder is not medical-device software, but dose calculation (e.g., insulin dosing) is Class IIb-III. The FDA draws the same boundary concretely: 21 CFR 880.6315 makes a "remote medication management system" (stores prescriptions, lets a professional remotely schedule, releases doses to the patient) a Class II device requiring 510(k), while simple reminder apps get enforcement discretion, and January 2026 FDA guidance further loosened general-wellness/CDS software. Commercial hospital delivery robots (Aethon TUG in 500+ hospitals, Swisslog/Savioke Relay with a locked temperature-controlled compartment, Diligent Robotics Moxi) transport medication daily as logistics/chain-of-custody tools without medical-device clearance for the transport function — a pharmacist loads, an authorized human unlocks, the robot never doses — and Switzerland's Lio care robot markets "medication reminders + transport" as a service robot. Crucially for an academic prototype, MDR/CE-marking and EU AI Act obligations attach only on "placing on the market or putting into service": AI Act Art. 2(6)/(8) explicitly exempts systems developed solely for scientific research, so a thesis prototype is out of scope of both regimes as long as it is never marketed and user studies use healthy volunteers under university ethics approval rather than patients (which would trigger MDR clinical-investigation rules). Claims to avoid in the thesis text: dosing decisions or calculations, diagnosis, physiological monitoring, and any claimed adherence/health outcome ("improves adherence" is a medical claim); safe framings are "assistive logistics aid," "reminder-and-transport assistant," "secure courier for caregiver-prepared medication," and "research prototype for evaluating noise-robust voice interaction." On privacy, EDPB Guidelines 02/2021 on virtual voice assistants stress data minimization and limiting transfer/storage of voice data, and medication schedules are GDPR Art. 9 health data — so fully on-device speech processing on the Raspberry Pi is a citable compliance advantage, and it resonates with Ukraine's GDPR-alignment Draft Law 8153 (first reading passed 20 Nov 2024, second reading pending, penalties up to UAH 150M/8% turnover). Ukraine is simultaneously drafting MDR/IVDR-aligned technical regulations (2025-2026, long transition), so the same intended-purpose logic will hold domestically. The academic field is thin: a 2025 systematic review of robot-assisted medication management found only 6 studies worldwide (Sweden, Finland, USA), reporting improved adherence and fewer errors but flagging privacy concerns and the need for ethical safeguards — evidence both of novelty and of accepted framing (robot assists, human retains responsibility). The commercial landscape validates demand without competing directly: smart pill dispensers (Hero $29.99-59.99/mo, MedMinder $125/mo, Pria $149.99 + $29.99/mo) are static countertop boxes in a market growing from $2.72B (2024) toward $5-6B (early 2030s), while mobile delivery robots are hospital-priced — leaving the low-cost, voice-first, mobile home/eldercare niche essentially open for a research contribution.

**Key facts:**

- EU MDR 2017/745 qualification hinges on manufacturer-stated intended purpose (Art. 2(1), Annex VIII classification rules); a transport/logistics robot with no medical claim is not a medical device; CE obligations attach only on 'placing on the market or putting into service' — never-marketed research prototypes are out of scope
- MDCG 2019-11 (EU software qualification guidance): a simple medication reminder app is NOT medical device software; software that calculates doses (e.g., insulin) is Class IIb-III medical device software — the reminder/dosing line is the critical claim boundary
- FDA 21 CFR 880.6315 'Remote Medication Management System' (classified Class II with special controls, Oct 2007): a device that stores prescribed meds, allows remote scheduling by a health professional, and releases doses on patient command requires 510(k) — exactly the feature set the thesis must NOT implement
- FDA applies enforcement discretion to apps that merely prompt patients to follow a predetermined dosing schedule or track medications; January 2026 FDA guidance further expanded general-wellness and CDS software exemptions (21st Century Cures Act baseline)
- Aethon TUG autonomous delivery robots operate in 500+ hospitals transporting medication, lab samples, supplies as a logistics tool; Swisslog/Savioke Relay (2018 launch for front-of-house medication delivery) uses a locked, temperature-controlled compartment as part of a chain-of-custody program — pharmacist loads, authorized human unlocks, robot never doses
- Diligent Robotics Moxi is offered as a subscription service for non-clinical nurse-support tasks including medication delivery; F&P Robotics' Lio (Switzerland) is marketed as a care service robot doing medication reminders and item transport in German/Swiss facilities without medical-device framing
- Consumer smart dispensers and prices (2025-2026): Hero $29.99/mo (12-mo prepaid) to $59.99/mo (no commitment); MedMinder $125/mo; Pria $149.99 device + $29.99/mo — all stationary countertop units, none mobile
- Smart pill dispenser market: $2.72B (2024) projected to $5.04B by 2032; automatic pill dispenser market projected to reach $6.26B by 2033 at ~10.5% CAGR (SNS Insider, Feb 2026)
- Ukraine: Technical Regulation No. 753 (CMU Resolution of 2 Oct 2013) mirrors EU MDD 93/42/EEC and uses the same intended-purpose test; MDR/IVDR-aligned replacement regulations drafted in 2025 with expected adoption ~2026 and long transitional periods; MoH Order No. 1771 (21 Nov 2025) approved EU-style HTA guidelines for medical devices
- Ukraine data protection: GDPR-aligned Draft Law No. 8153 passed first reading 20 Nov 2024, second reading pending as of mid-2026; will create an independent DPA and fines up to UAH 150 million or 8% of annual turnover — strengthens the on-device-processing motivation domestically
- EDPB Guidelines 02/2021 on Virtual Voice Assistants (final 14 July 2021): require data minimization, limited storage periods, and suggest technologies that avoid recording background voices; voice data can reveal health status and medication schedules are GDPR Art. 9 special-category health data — on-device processing avoids cloud transfer entirely
- EU AI Act Art. 2(6)/(8): AI systems developed and used solely for scientific research and development are exempt; high-risk obligations phase in from 2 Aug 2026 but apply only once a system is placed on the market or deployed operationally — the exemption breaks if the prototype enters real service
- MDR clinical-investigation rules (Art. 62) trigger only when a device is tested on human subjects for a medical purpose; usability/HRI studies with healthy volunteers under university research-ethics (bioethics committee) approval avoid this entirely
- 2025 mixed-method systematic review of robot-assisted medication management in home/long-term care (PubMed 40685794): only 6 studies included (Sweden, Finland, USA); found improved adherence, fewer medication errors, enhanced coordination, supported autonomy; challenges: incompatibility with liquid medications, privacy concerns, reluctance over reduced human contact; adoption requires structured training, ethical safeguards, user-centered design
- Ethics literature on eldercare robots (MEESTAR model, seven moral dimensions) flags autonomy, privacy, dignity, deception, loneliness; a care robot CAN meet the medical-device definition if it claims to compensate functional disability — another claim to avoid

**Implications for the thesis:**

- Frame the application as 'voice-controlled assistive logistics aid for medication delivery' (підвезення), not 'dispensing' (видача): delivery of a sealed, caregiver-prepared container matches the unregulated TUG/Relay/Moxi logistics precedent, while autonomous dispensing tied to a schedule replicates FDA Class II 880.6315 / EU higher-class territory
- If the servo-lidded secure compartment is chosen over the arm, present it as chain-of-custody security (locked in transit, opened by an authorized person's voice command at the destination), explicitly mirroring Swisslog Relay's locked-compartment model — this turns a regulatory risk into a cited industry-standard design pattern
- Write an explicit 'scope and non-claims' paragraph in the thesis: the robot does not decide, calculate, or verify doses; does not diagnose or monitor health; makes no adherence-outcome claims; a human caregiver retains full responsibility for the medication — cite MDCG 2019-11 and 21 CFR 880.6315 as the boundaries being deliberately respected
- The academic-prototype safe harbor is solid: MDR CE-marking and EU AI Act obligations attach only on market placement, and AI Act Art. 2(6)/(8) exempts pure research systems — state that the prototype is a research artifact, and run any user evaluation with healthy volunteers under university bioethics approval rather than with patients or real prescriptions
- On-device voice processing becomes a first-class thesis argument, not a hardware limitation: cite EDPB Guidelines 02/2021 and GDPR Art. 9 (medication schedules = health data) to argue that local KWS/ASR on the Pi 5 is privacy-by-design — doubly relevant in eldercare homes and aligned with Ukraine's Draft Law 8153 GDPR harmonization
- The motivation chapter can cite the medication-adherence problem and market growth ($2.72B to $5B+ dispenser market; $30-125/mo subscription products) as context, but must attribute claimed contributions only to the approved science (ego-noise-robust ASR, ~200 ms stop KWS, DoA+lidar localization) — health outcomes are motivation, not claims
- The gap statement writes itself: stationary dispensers (Hero, MedMinder, Pria) cannot come to a person with limited mobility; hospital delivery robots cost tens of thousands and target institutions; the 2025 systematic review found only 6 studies of robot-assisted medication management worldwide — a <$500 voice-first mobile courier for home/eldercare is a defensible novel application layer
- Demo narrative that stays safe and showcases every approved science component: caregiver voice-teaches locations ('kitchen', 'grandmother's chair'), loads and locks the compartment, commands delivery while motors run (ego-noise robustness), recipient calls 'come here' (DoA+lidar), 'stop' works at any moment (safety KWS), authorized voice opens the lid — reminder-and-transport only, human-in-the-loop throughout
- Ukraine positioning: Technical Regulation 753 uses the same intended-purpose test as EU MDD/MDR, so the non-medical framing holds domestically; mentioning the ongoing 2025-2026 MDR-alignment reform and Draft Law 8153 in the thesis demonstrates regulatory awareness examiners will credit
- Include a short ethics section using the eldercare-robotics literature (MEESTAR dimensions: autonomy, privacy, dignity; the 2025 review's findings on training and ethical safeguards) — it strengthens the medical framing academically at zero cost to the technical contribution, and avoid any 'compensates for disability' phrasing which could itself constitute a medical-device claim

**Sources:**

- https://www.ecfr.gov/current/title-21/chapter-I/subchapter-H/part-880/subpart-G/section-880.6315
- https://www.federalregister.gov/documents/2007/10/19/E7-20633/medical-devices-general-hospital-and-personal-use-devices-classification-of-remote-medication
- https://health.ec.europa.eu/system/files/2020-09/md_mdcg_2019_11_guidance_en_0.pdf
- https://www.mediacc.de/en/medizinprodukte-wiki/mdcg-2019-11-leitfaden-zur-qualifizierung-und-klassifizierung-von-software-unter-mdr-ivdr
- https://www.mddionline.com/software/fda-clarifies-when-software-wellness-products-are-not-medical-devices
- https://www.arnoldporter.com/en/perspectives/advisories/2026/01/fda-cuts-red-tape-on-clinical-decision-support-software
- https://decomplix.com/medical-device-classification-eu-mdr/
- https://cms.law/en/ukr/legal-updates/ukraine-moves-forward-with-mdr-and-ivdr-implementation
- http://ukraine-raa.com/en/news/ukraine-mdr-ivdr-regulation-2025/
- https://cms.law/en/ukr/legal-updates/ukraine-approves-new-hta-guidelines-for-medical-devices
- https://jerelo.nl/en/services/which-technical-regulations-apply-to-medical-devices-in-ukraine/
- https://www.edpb.europa.eu/system/files/2021-03/edpb_guidelines_022021_virtual_voice_assistants_adopted-public-consultation_en.pdf
- https://www.dataguidance.com/news/eu-edpb-publishes-final-guidelines-virtual-voice
- https://casrai.org/guides/eu-ai-act-obligations-and-exemptions-for-research-organizations
- https://www.timelex.eu/en/blog/navigating-legal-maze-ai-autonomous-robots-and-eus-regulatory-overhaul
- https://academic.oup.com/grurint/article/74/10/903/8238058
- https://blog.johner-institute.com/regulatory-affairs/clinical-investigations-of-medical-devices/
- https://www.prnewswire.com/news-releases/swisslog-healthcare-rolls-out-the-first-robot-for-front-of-house-medication-delivery-at-the-american-society-of-health-system-pharmacists-midyear-clinical-meeting-300758541.html
- https://www.swisslog-healthcare.com/en-us/medication-management/transport/medication-transport
- https://www.azorobotics.com/Article.aspx?ArticleID=725
- https://www.fp-robotics.com/en/Lio/
- https://herohealth.com/medication-reminder/
- https://www.theseniorlist.com/medication/dispensers/
- https://elderlivinghub.com/reviews/pria-medication-dispenser-review/
- https://www.globenewswire.com/news-release/2026/02/11/3236245/0/en/Automatic-Pill-Dispenser-Market-to-Reach-USD-6-26-Billion-by-2033-Amid-Rising-Demand-for-Smart-Medication-Management-Solutions-SNS-Insider.html
- https://www.databridgemarketresearch.com/reports/global-smart-pill-dispenser-market
- https://pubmed.ncbi.nlm.nih.gov/40685794/
- https://www.researchgate.net/publication/364521922_Ethical_Challenges_of_Assistive_Robotics_in_the_Elderly_Care_Review_and_Reflection
- https://www.recordinglaw.com/world-laws/world-data-privacy-laws/ukraine-data-privacy-laws/
- https://eu4digitalua.eu/en/news/rada-supports-draft-law-on-personal-data-protection-in-first-reading/
- https://www.theworldlawgroup.com/membership/news/news-gdpr-size-penalties-for-personal-data-protection-violations-what-can-individuals-and-businesses-expect-in-ukraine
