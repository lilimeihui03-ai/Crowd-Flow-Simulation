/*---------------------------------------------------------------------------*\
License
    This file is derived from rhoCentralFoam, part of OpenFOAM
    (Copyright (C) 2011-2017 OpenFOAM Foundation, 2019 OpenCFD Ltd.).

    OpenFOAM is free software: you can redistribute it and/or modify it
    under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    OpenFOAM is distributed in the hope that it will be useful, but WITHOUT
    ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
    FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License
    for more details.

    You should have received a copy of the GNU General Public License
    along with OpenFOAM.  If not, see <http://www.gnu.org/licenses/>.

Application
    crowdCentralFoam

Description
    Second-order (Payne-Whitham type) macroscopic pedestrian flow solver,
    using the central-upwind schemes of Kurganov and Tadmor as implemented
    in rhoCentralFoam.

        ddt(rho)   + div(rho U)             = 0
        ddt(rho U) + div(rho U U) + grad(p) = rho (Ue(rho) e - U)/tau

    with
        p       = c0^2 rhoMax/gamma (rho/rhoMax)^gamma    crowd pressure
        Ue(rho) = uMax max(1 - rho/rhoMax, 0)             desired speed
        e                                                 unit vector from the negative
                                                          gradient of exit distance
                                                          (selected patchDistMethod)

    Compared with rhoCentralFoam there is no energy equation, no
    thermophysical model and no viscous or turbulence terms.

\*---------------------------------------------------------------------------*/

#include "argList.H"
#include "Time.H"
#include "fvMesh.H"
#include "volFields.H"
#include "surfaceFields.H"
#include "fvMatrices.H"
#include "fvc.H"
#include "fvcDiv.H"
#include "fvcGrad.H"
#include "surfaceInterpolate.H"
#include "fvcSurfaceIntegrate.H"
#include "fvcFlux.H"
#include "fvm.H"

#include "patchDistMethod.H"
#include "fvSchemes.H"
#include "wordReList.H"
#include "calculatedFvPatchFields.H"

using namespace Foam;

// * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * //

namespace Foam
{

//- Limited reconstruction of vf on faces, from the owner (dir = +1) or the
//  neighbour (dir = -1) side. Same as rhoCentralFoam's directionInterpolate.H
template<class Type>
tmp<SurfaceField<Type>> interpolate
(
    const VolField<Type>& vf,
    const surfaceScalarField& dir,
    const word& reconFieldName = word::null
)
{
    tmp<SurfaceField<Type>> tsf
    (
        fvc::interpolate
        (
            vf,
            dir,
            "reconstruct("
          + (reconFieldName != word::null ? reconFieldName : vf.name())
          + ')'
        )
    );

    tsf.ref().rename(vf.name() + '_' + dir.name());

    return tsf;
}

}

// * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * //

int main(int argc, char *argv[])
{
    argList::addNote
    (
        "Second-order macroscopic pedestrian flow solver based on the"
        " central-upwind schemes of Kurganov and Tadmor."
    );

    #include "setRootCase.H"
    #include "createTime.H"
    #include "createMesh.H"
    #include "createFields.H"
    #include "createTimeControls.H"

    // * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * //

    word fluxScheme("Kurganov");
    mesh.schemes().dict().readIfPresent("fluxScheme", fluxScheme);
    if (fluxScheme != "Tadmor" && fluxScheme != "Kurganov")
    {
        FatalErrorInFunction
            << "fluxScheme: " << fluxScheme
            << " is not a valid choice. Options are: Tadmor, Kurganov"
            << abort(FatalError);
    }
    Info<< "fluxScheme: " << fluxScheme << endl;

    const dimensionedScalar v_zero(dimVolume/dimTime, Zero);
    const dimensionedScalar v_small("v_small", dimVolume/dimTime, VSMALL);
    const dimensionedScalar rTau("rTau", 1.0/tau);
    const dimensionedScalar rhoZero(dimCrowdDensity, Zero);

    scalar CoNum = 0.0;
    scalar meanCoNum = 0.0;

    Info<< "\nStarting time loop\n" << endl;

    while (runTime.run())
    {
        // --- Directed interpolation of density and velocity onto faces

        surfaceScalarField rho_pos(max(interpolate(rho, pos), rhoZero));
        surfaceScalarField rho_neg(max(interpolate(rho, neg), rhoZero));

        // Reconstruct velocity rather than momentum, so that no division by
        // density is needed on faces next to empty regions
        surfaceVectorField U_pos(interpolate(U, pos));
        surfaceVectorField U_neg(interpolate(U, neg));

        surfaceVectorField rhoU_pos("rhoU_pos", rho_pos*U_pos);
        surfaceVectorField rhoU_neg("rhoU_neg", rho_neg*U_neg);

        surfaceScalarField p_pos("p_pos", pCoeff*pow(rho_pos/rhoMax, gamma));
        surfaceScalarField p_neg("p_neg", pCoeff*pow(rho_neg/rhoMax, gamma));

        surfaceScalarField phiv_pos("phiv_pos", U_pos & mesh.Sf());

        surfaceScalarField phiv_neg("phiv_neg", U_neg & mesh.Sf());


        // Wave speed c = sqrt(dp/drho)
        surfaceScalarField cSf_pos
        (
            "cSf_pos",
            c0*pow(rho_pos/rhoMax, 0.5*(gamma - 1))*mesh.magSf()
        );
        surfaceScalarField cSf_neg
        (
            "cSf_neg",
            c0*pow(rho_neg/rhoMax, 0.5*(gamma - 1))*mesh.magSf()
        );

        surfaceScalarField ap
        (
            "ap",
            max(max(phiv_pos + cSf_pos, phiv_neg + cSf_neg), v_zero)
        );
        surfaceScalarField am
        (
            "am",
            min(min(phiv_pos - cSf_pos, phiv_neg - cSf_neg), v_zero)
        );

        // ap - am vanishes where the crowd is absent and at rest
        surfaceScalarField a_pos
        (
            "a_pos",
            ap/max(ap - am, v_small)
        );

        surfaceScalarField amaxSf("amaxSf", max(mag(am), mag(ap)));

        surfaceScalarField aSf("aSf", am*a_pos);

        if (fluxScheme == "Tadmor")
        {
            aSf = -0.5*amaxSf;
            a_pos = 0.5;
        }

        surfaceScalarField a_neg("a_neg", 1.0 - a_pos);

        phiv_pos *= a_pos;
        phiv_neg *= a_neg;

        surfaceScalarField aphiv_pos("aphiv_pos", phiv_pos - aSf);
        surfaceScalarField aphiv_neg("aphiv_neg", phiv_neg + aSf);

        amaxSf = max(mag(aphiv_pos), mag(aphiv_neg));

        // --- Wave-speed based Courant number and time step

        if (mesh.nInternalFaces())
        {
            scalarField sumAmaxSf(fvc::surfaceSum(amaxSf)().primitiveField());
            CoNum =
                0.5*gMax(sumAmaxSf/mesh.V().primitiveField())*runTime.deltaTValue();
            meanCoNum =
                0.5*(gSum(sumAmaxSf)/gSum(mesh.V().primitiveField()))
               *runTime.deltaTValue();
        }
        Info<< "Mean and max Courant Numbers = "
            << meanCoNum << " " << CoNum << endl;

        #include "readTimeControls.H"
        #include "setCrowdDeltaT.H"

        ++runTime;

        Info<< "Time = " << runTime.name() << nl << endl;

        phi = aphiv_pos*rho_pos + aphiv_neg*rho_neg;

        surfaceVectorField phiU(aphiv_pos*rhoU_pos + aphiv_neg*rhoU_neg);


        surfaceVectorField phiUp(phiU + (a_pos*p_pos + a_neg*p_neg)*mesh.Sf());

        // --- Solve density
        solve(fvm::ddt(rho) + fvc::div(phi));

        // Remove undershoots at the edge of the crowd. The pedestrian count
        // printed below shows how much this changes the total.
        rho.max(rhoZero);

        // --- Solve momentum, with relaxation to the desired velocity
        //     treated implicitly
        volScalarField Ue("Ue", uMax*max(1.0 - rho/rhoMax, scalar(0)));

        solve
        (
            fvm::ddt(rhoU) + fvc::div(phiUp)
         ==
            rTau*rho*Ue*desiredDirection
          - fvm::Sp(rTau, rhoU)
        );

        // Velocity from momentum, damped to zero where rho < rhoMin so that
        // nearly empty cells cannot produce large velocities
        // (Kurganov & Petrova, Commun. Math. Sci. 5, 2007)
        {
            const volScalarField rho4(pow4(rho));
            U = rhoU*(Foam::sqrt(2.0)*rho/sqrt(rho4 + max(rho4, pow4(rhoMin))));
        }
        U.correctBoundaryConditions();
        rhoU = rho*U;

        p = pCoeff*pow(rho/rhoMax, gamma);

        Info<< "Pedestrians in domain = "
            << fvc::domainIntegrate(rho).value()
            << "  rho min/max = " << gMin(rho) << " " << gMax(rho)
            << "  max(mag(U)) = " << gMax(mag(U.primitiveField())) << endl;

        runTime.write();

        Info<< "ExecutionTime = " << runTime.elapsedCpuTime() << " s"
            << "  ClockTime = " << runTime.elapsedClockTime() << " s"
            << nl << endl;
    }

    Info<< "End\n" << endl;

    return 0;
}

// ************************************************************************* //
