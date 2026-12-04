Info<< "Reading crowdProperties\n" << endl;

IOdictionary crowdProperties
(
    IOobject
    (
        "crowdProperties",
        runTime.constant(),
        mesh,
        IOobject::MUST_READ,
        IOobject::NO_WRITE
    )
);

// Pedestrian density is stored per unit volume. On a 2-D mesh that is one
// cell and exactly 1 m thick it is numerically the density per m^2.
const dimensionSet dimCrowdDensity(0, -3, 0, 0, 0, 0, 0);

const dimensionedScalar uMax("uMax", dimVelocity, crowdProperties);
const dimensionedScalar rhoMax("rhoMax", dimCrowdDensity, crowdProperties);
const dimensionedScalar tau("tau", dimTime, crowdProperties);
const dimensionedScalar c0("c0", dimVelocity, crowdProperties);
const scalar gamma(crowdProperties.lookup<scalar>("gamma"));

// Density below which a cell is treated as empty (velocity damped to zero)
const dimensionedScalar rhoMin
(
    "rhoMin",
    dimCrowdDensity,
    crowdProperties.lookupOrDefault<scalar>("rhoMin", 1e-3)
);

// p = pCoeff*(rho/rhoMax)^gamma, so that dp/drho = c0^2 at rho = rhoMax
const dimensionedScalar pCoeff("pCoeff", sqr(c0)*rhoMax/gamma);

Info<< "Reading field rho\n" << endl;
volScalarField rho
(
    IOobject
    (
        "rho",
        runTime.name(),
        mesh,
        IOobject::MUST_READ,
        IOobject::AUTO_WRITE
    ),
    mesh
);

Info<< "Reading field U\n" << endl;
volVectorField U
(
    IOobject
    (
        "U",
        runTime.name(),
        mesh,
        IOobject::MUST_READ,
        IOobject::AUTO_WRITE
    ),
    mesh
);

volVectorField rhoU
(
    IOobject
    (
        "rhoU",
        runTime.name(),
        mesh,
        IOobject::NO_READ,
        IOobject::NO_WRITE
    ),
    rho*U
);

volScalarField p
(
    IOobject
    (
        "p",
        runTime.name(),
        mesh,
        IOobject::NO_READ,
        IOobject::AUTO_WRITE
    ),
    pCoeff*pow(max(rho, rhoMin)/rhoMax, gamma),
    calculatedFvPatchScalarField::typeName
);

surfaceScalarField pos
(
    IOobject("pos", runTime.name(), mesh),
    mesh,
    dimensionedScalar("pos", dimless, 1.0)
);

surfaceScalarField neg
(
    IOobject("neg", runTime.name(), mesh),
    mesh,
    dimensionedScalar("neg", dimless, -1.0)
);

surfaceScalarField phi("phi", fvc::flux(rhoU));


// --- Route choice: negative gradient of distance to selected exit patches.
// The selected patchDistMethod defines this distance. A distance-to-patch
// calculation alone does not establish globally shortest obstacle-aware paths;
// inspect desiredDirection against the actual geometry before interpretation.

const labelHashSet exitPatchIDs
(
    mesh.boundaryMesh().patchSet
    (
        crowdProperties.lookup<wordReList>("exitPatches")
    )
);

if (exitPatchIDs.empty())
{
    FatalIOErrorInFunction(crowdProperties)
        << "No patches match exitPatches" << exit(FatalIOError);
}

Info<< "Calculating distance to exit patches "
    << crowdProperties.lookup<wordReList>("exitPatches") << nl << endl;

volScalarField exitDist
(
    IOobject
    (
        "exitDist",
        runTime.name(),
        mesh,
        IOobject::NO_READ,
        IOobject::NO_WRITE
    ),
    mesh,
    dimensionedScalar(dimLength, Zero),
    patchDistMethod::patchTypes<scalar>(mesh, exitPatchIDs)
);

patchDistMethod::New
(
    crowdProperties.subDict("route"),
    mesh,
    exitPatchIDs
)->correct(exitDist);

volVectorField desiredDirection
(
    IOobject
    (
        "desiredDirection",
        runTime.name(),
        mesh,
        IOobject::NO_READ,
        IOobject::NO_WRITE
    ),
    -fvc::grad(exitDist)
);
desiredDirection /= mag(desiredDirection) + SMALL;

// Cell centres and volumes, for post-processing outside OpenFOAM
volVectorField cellCentres
(
    IOobject("cellCentres", runTime.name(), mesh),
    mesh.C(),
    calculatedFvPatchVectorField::typeName
);

volScalarField cellVolume
(
    IOobject("cellVolume", runTime.name(), mesh),
    mesh,
    dimensionedScalar(dimVolume, Zero)
);
cellVolume.primitiveFieldRef() = mesh.V();

// These are fixed for the run, so write them once with the initial fields
exitDist.write();
desiredDirection.write();
cellCentres.write();
cellVolume.write();
