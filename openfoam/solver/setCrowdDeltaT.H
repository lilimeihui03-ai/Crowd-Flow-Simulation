// Courant-based adaptive time step for this standalone crowd solver.
// No fvModels are constructed here: its relaxation source is coded directly.
// Retain the Foundation v13 general controller's 20% growth cap and maxCo cap.
// This is not a local time-stepping (LTS) method.
if (adjustTimeStep)
{
    scalar crowdDeltaT = 1.2*runTime.deltaTValue();

    if (CoNum > small)
    {
        crowdDeltaT = min
        (
            crowdDeltaT,
            maxCo/CoNum*runTime.deltaTValue()
        );
    }

    runTime.setDeltaT(min(crowdDeltaT, maxDeltaT));
    Info<< "deltaT = " << runTime.deltaTValue() << endl;
}
