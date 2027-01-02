#include "DriveScene.h"

namespace
{
	struct FDriveTheme
	{
		FLinearColor Sky, Ground, Marking, Path, PathWarning, Alert, Car, Lead, Selected, Ego, Glass, Tyre, Box;
		float Shadow;
	};
	FLinearColor Rgb(float R, float G, float B, float A = 1.f) { return FLinearColor(R / 255.f, G / 255.f, B / 255.f, A); }

	FDriveTheme MakeDriveTheme(bool bDark)
	{
		FDriveTheme T;
		T.PathWarning = Rgb(255, 205, 0); T.Alert = Rgb(255, 120, 0);
		if (bDark)
		{
			T.Sky = Rgb(20, 22, 26); T.Ground = Rgb(38, 41, 46); T.Marking = Rgb(150, 155, 163); T.Path = Rgb(62, 120, 235);
			T.Car = Rgb(132, 138, 147); T.Lead = Rgb(186, 191, 199); T.Selected = Rgb(70, 140, 255); T.Ego = Rgb(222, 225, 230);
			T.Glass = Rgb(28, 31, 36); T.Tyre = Rgb(14, 15, 17); T.Box = Rgb(150, 155, 163); T.Shadow = 0.45f;
		}
		else
		{
			T.Sky = Rgb(238, 240, 242); T.Ground = Rgb(216, 219, 223); T.Marking = Rgb(128, 134, 142); T.Path = Rgb(52, 116, 240);
			T.Car = Rgb(168, 173, 180); T.Lead = Rgb(74, 79, 87); T.Selected = Rgb(40, 110, 245); T.Ego = Rgb(250, 251, 252);
			T.Glass = Rgb(52, 57, 65); T.Tyre = Rgb(38, 41, 46); T.Box = Rgb(190, 194, 200); T.Shadow = 0.30f;
		}
		return T;
	}

	constexpr float FadeFrom = 70.f, FadeTo = 135.f;       // m from the ego vehicle: everything dissolves into the background
	constexpr float NearPlane = 0.5f;

	class FDrivePainter
	{
	public:
		FDrivePainter(const FDriveCamera& InCam, const FDriveTheme& InTheme, TArray<FDriveBatch>& InOut) : Cam(InCam), Theme(InTheme), Out(InOut)
		{
			const float CP = FMath::Cos(Cam.Pitch), SP = FMath::Sin(Cam.Pitch), CY = FMath::Cos(Cam.Yaw), SY = FMath::Sin(Cam.Yaw);
			F = FVector(CP * CY, CP * SY, SP);
			R = FVector(SY, -CY, 0.f);
			U = FVector(-SP * CY, -SP * SY, CP);
			Focal = 0.5f * Cam.Size.X / FMath::Tan(0.5f * Cam.FovH);
		}

		void NewBatch() { Out.Add(FDriveBatch()); }

		float Fade(float X, float Y) const
		{
			return 1.f - FMath::Clamp((FMath::Sqrt(X * X + Y * Y) - FadeFrom) / (FadeTo - FadeFrom), 0.f, 1.f);
		}

		/** Convex polygon with one colour per corner, clipped at the near plane, with a soft one-pixel rim against staircase edges. */
		void Poly(const TArray<FVector>& P, const TArray<FLinearColor>& C, bool bRim = true)
		{
			TArray<FDriveVertex> S;
			const int32 N = P.Num();
			for (int32 i = 0; i < N; ++i)
			{
				const int32 j = (i + 1) % N;
				const FVector A = ToCamera(P[i]), B = ToCamera(P[j]);
				if (A.X >= NearPlane) { S.Add(Screen(A, C[i])); }
				if ((A.X >= NearPlane) != (B.X >= NearPlane))
				{
					const float T = (NearPlane - A.X) / (B.X - A.X);
					S.Add(Screen(A + (B - A) * T, Mix(C[i], C[j], T)));
				}
			}
			ScreenPoly(S, bRim);
		}

		void Poly(const TArray<FVector>& P, const FLinearColor& C)
		{
			TArray<FLinearColor> Cs;
			for (int32 i = 0; i < P.Num(); ++i) { Cs.Add(C); }
			Poly(P, Cs);
		}

		void ScreenPoly(const TArray<FDriveVertex>& S, bool bRim)
		{
			const int32 N = S.Num();
			if (N < 3) return;
			float Area = 0.f, MinX = 1e9f, MaxX = -1e9f, MinY = 1e9f, MaxY = -1e9f;
			for (int32 i = 0; i < N; ++i)
			{
				const FVector2D& A = S[i].P; const FVector2D& B = S[(i + 1) % N].P;
				Area += A.X * B.Y - B.X * A.Y;
				MinX = FMath::Min(MinX, A.X); MaxX = FMath::Max(MaxX, A.X); MinY = FMath::Min(MinY, A.Y); MaxY = FMath::Max(MaxY, A.Y);
			}
			if (MaxX < -2.f || MinX > Cam.Size.X + 2.f || MaxY < -2.f || MinY > Cam.Size.Y + 2.f) return;
			if (FMath::Abs(Area) < 1e-3f) return;
			FDriveBatch& B = Out[Out.Num() - 1];
			const int32 Base = B.V.Num();
			for (const FDriveVertex& V : S) { B.V.Add(V); }
			for (int32 i = 1; i + 1 < N; ++i) { B.I.Add(Base); B.I.Add(Base + i); B.I.Add(Base + i + 1); }
			if (!bRim) return;
			const float Side = Area > 0.f ? 1.f : -1.f;                 // outward normal of an edge (dx, dy) is Side * (dy, -dx)
			TArray<FVector2D> Normal;
			for (int32 i = 0; i < N; ++i)
			{
				const FVector2D D = S[(i + 1) % N].P - S[i].P;
				const float L = FMath::Max(FMath::Sqrt(D.X * D.X + D.Y * D.Y), 1e-4f);
				Normal.Add(FVector2D(Side * D.Y / L, -Side * D.X / L));
			}
			for (int32 i = 0; i < N; ++i)
			{
				const FVector2D& N0 = Normal[(i + N - 1) % N]; const FVector2D& N1 = Normal[i];
				const float K = 1.f / FMath::Max(1.f + N0.X * N1.X + N0.Y * N1.Y, 0.5f);
				FDriveVertex V = S[i];
				V.P = V.P + (N0 + N1) * (K * 1.1f);
				V.C.A = 0.f;
				B.V.Add(V);
			}
			for (int32 i = 0; i < N; ++i)
			{
				const int32 j = (i + 1) % N;
				const int32 Q[6] = { Base + i, Base + j, Base + N + j, Base + i, Base + N + j, Base + N + i };
				for (int32 q : Q) { B.I.Add(q); }
			}
		}

		void Background()
		{
			// horizon line of the flat world; the ground takes the sky colour there and gets darker towards the viewer
			const float Horizon = 0.5f * Cam.Size.Y + FMath::Tan(Cam.Pitch) * Focal;
			const float H = FMath::Clamp(Horizon, 0.f, Cam.Size.Y);
			const float W = Cam.Size.X, Y1 = Cam.Size.Y, Mid = H + 0.45f * (Y1 - H);
			auto Band = [&](float A, float B, const FLinearColor& Ca, const FLinearColor& Cb)
			{
				if (B - A < 0.5f) return;
				TArray<FDriveVertex> S;
				S.Add({ FVector2D(0.f, A), Ca }); S.Add({ FVector2D(W, A), Ca }); S.Add({ FVector2D(W, B), Cb }); S.Add({ FVector2D(0.f, B), Cb });
				ScreenPoly(S, false);
			};
			Band(0.f, H, Theme.Sky, Theme.Sky);
			Band(H, Mid, Theme.Sky, Theme.Ground);
			Band(Mid, Y1, Theme.Ground, Theme.Ground);
		}

		/** Ribbon on the ground, fading with distance. */
		void Ribbon(const TArray<FVector2D>& P, float Width, const FLinearColor& Col, float AlphaEnd = 1.f)
		{
			const int32 N = P.Num();
			if (N < 2) return;
			TArray<FVector2D> Left, Right; TArray<FLinearColor> C;
			for (int32 i = 0; i < N; ++i)
			{
				const FVector2D A = P[FMath::Max(i - 1, 0)], B = P[FMath::Min(i + 1, N - 1)];
				const FVector2D D = B - A; const float L = FMath::Max(FMath::Sqrt(D.X * D.X + D.Y * D.Y), 1e-4f);
				const FVector2D Nrm(-D.Y / L * 0.5f * Width, D.X / L * 0.5f * Width);
				Left.Add(P[i] + Nrm); Right.Add(P[i] - Nrm);
				FLinearColor K = Col; K.A *= Fade(P[i].X, P[i].Y) * (1.f + (AlphaEnd - 1.f) * i / (N - 1)); C.Add(K);
			}
			for (int32 i = 0; i + 1 < N; ++i)
			{
				if (C[i].A < 0.01f && C[i + 1].A < 0.01f) continue;
				TArray<FVector> Q; TArray<FLinearColor> Cq;
				Q.Add(Ground(Left[i])); Q.Add(Ground(Left[i + 1])); Q.Add(Ground(Right[i + 1])); Q.Add(Ground(Right[i]));
				Cq.Add(C[i]); Cq.Add(C[i + 1]); Cq.Add(C[i + 1]); Cq.Add(C[i]);
				if (Width < 0.6f) { Poly(Q, Cq); }
				else { Poly(Q, Cq, false); RibbonRim(Left[i], Left[i + 1], Right[i], Right[i + 1], C[i], C[i + 1]); }
			}
		}

		/** Orange field at one side of the picture with arrows pointing out of the lane. */
		void SideAlert(bool bLeft)
		{
			const float W = Cam.Size.X, H = Cam.Size.Y, Wide = DriveAlertWidth * W;
			auto Shape = [&](const TArray<FVector2D>& P, const FLinearColor& A, const FLinearColor& B, bool bRim)
			{
				// A: colour at the picture edge, B: at the inner edge
				TArray<FDriveVertex> S;
				for (const FVector2D& Q : P)
				{
					const float T = FMath::Clamp(Q.X / Wide, 0.f, 1.f);
					S.Add({ FVector2D(bLeft ? Q.X : W - Q.X, Q.Y), Mix(A, B, T) });
				}
				ScreenPoly(S, bRim);
			};
			FLinearColor Outer = Theme.Alert, Inner = Theme.Alert;
			Outer.A = 0.80f; Inner.A = 0.45f;
			TArray<FVector2D> Field;
			Field.Add(FVector2D(0.f, 0.f)); Field.Add(FVector2D(Wide, 0.f)); Field.Add(FVector2D(Wide, H)); Field.Add(FVector2D(0.f, H));
			Shape(Field, Outer, Inner, false);
			const float R0 = FMath::Min(0.16f * Wide, 0.06f * H), Cy = 0.36f * H;
			const FLinearColor Ink = Rgb(255, 255, 255);
			for (int32 i = 0; i < 2; ++i)
			{
				const float X = 0.5f * Wide + (i == 0 ? 0.75f : -0.55f) * R0, T = 0.42f * R0;       // arrow tip towards the picture edge
				TArray<FVector2D> Up, Down;
				Up.Add(FVector2D(X - R0, Cy)); Up.Add(FVector2D(X, Cy - R0)); Up.Add(FVector2D(X + T, Cy - R0)); Up.Add(FVector2D(X - R0 + T, Cy));
				Down.Add(FVector2D(X - R0, Cy)); Down.Add(FVector2D(X, Cy + R0)); Down.Add(FVector2D(X + T, Cy + R0)); Down.Add(FVector2D(X - R0 + T, Cy));
				Shape(Up, Ink, Ink, true); Shape(Down, Ink, Ink, true);
			}
		}

		// ------------------------------------------------ objects
		void Object(const FDriveObject& InO)
		{
			O = &InO;
			CosY = FMath::Cos(O->Yaw); SinY = FMath::Sin(O->Yaw);
			Alpha = O->bEgo ? 1.f : Fade(O->Pos.X, O->Pos.Y);
			if (Alpha < 0.02f) return;
			const FLinearColor Paint = O->bSelected ? Theme.Selected : O->bEgo ? Theme.Ego : O->bLead ? Theme.Lead : Theme.Car;
			const FLinearColor Cargo = O->bSelected || O->bLead ? Mix(Paint, Theme.Box, 0.35f) : O->bEgo ? Theme.Ego : Theme.Box;
			const float L = O->L, W = O->W, H = O->H, X1 = 0.5f * L, Y1 = 0.5f * W;
			if (O->Shape != EDriveShape::Pedestrian && O->Shape != EDriveShape::Bicycle) { Shadow(X1, Y1, 0.7f); }
			switch (O->Shape)
			{
			case EDriveShape::Car:
				Wheels(0.31f * L, -0.31f * L, Y1 * 0.97f, 0.33f);
				Loft({ { 0.50f, 0.74f, 0.40f }, { 0.44f, 0.93f, 0.50f }, { 0.26f, 1.f, 0.575f }, { -0.30f, 1.f, 0.62f }, { -0.46f, 0.94f, 0.60f }, { -0.50f, 0.78f, 0.50f } }, 0.17f, Paint);
				Lights(H);
				Wheels(0.31f * L, -0.31f * L, Y1 * 1.0f, 0.33f);
				Cabin(0.27f * L, -0.44f * L, 0.90f * Y1, 0.58f * H, 0.07f * L, -0.28f * L, 0.68f * Y1, H, Paint);
				break;
			case EDriveShape::Van:
				Loft({ { 0.50f, 0.82f, 0.48f }, { 0.44f, 0.96f, 0.55f }, { 0.34f, 1.f, 0.60f }, { -0.49f, 1.f, 0.60f }, { -0.50f, 0.96f, 0.60f } }, 0.14f, Paint);
				Lights(H);
				Wheels(0.33f * L, -0.31f * L, Y1, 0.35f);
				Cabin(0.36f * L, -0.49f * L, 0.97f * Y1, 0.60f * H, 0.19f * L, -0.47f * L, 0.84f * Y1, H, Paint);
				break;
			case EDriveShape::Truck:
			{
				const float Cab = L < 3.5f ? L : FMath::Min(2.3f, 0.45f * L), Gap = L > 7.f ? 0.5f : 0.1f;      // < 3.5 m: cab only
				const float B1 = X1 - Cab - Gap;
				TruckParts(B1, -X1, X1, X1 - Cab, Y1, H, Paint, Cargo);
				break;
			}
			case EDriveShape::Trailer:
				TruckParts(X1, -X1, X1, X1, Y1, H, Paint, Cargo);
				break;
			case EDriveShape::Bus:
				Box(X1, -X1, Y1, 0.35f, H, Paint, Paint);
				if (Faces(FVector(0.f, 1.f, 0.f), FVector(0.f, Y1, 1.f))) { Quad(FVector(0.47f * L, Y1, 0.45f * H), FVector(-0.48f * L, Y1, 0.45f * H), FVector(-0.48f * L, Y1, 0.86f * H), FVector(0.47f * L, Y1, 0.86f * H), Theme.Glass); }
				if (Faces(FVector(0.f, -1.f, 0.f), FVector(0.f, -Y1, 1.f))) { Quad(FVector(0.47f * L, -Y1, 0.45f * H), FVector(-0.48f * L, -Y1, 0.45f * H), FVector(-0.48f * L, -Y1, 0.86f * H), FVector(0.47f * L, -Y1, 0.86f * H), Theme.Glass); }
				if (Faces(FVector(1.f, 0.f, 0.f), FVector(X1, 0.f, 1.f))) { Quad(FVector(X1, 0.9f * Y1, 0.38f * H), FVector(X1, -0.9f * Y1, 0.38f * H), FVector(X1, -0.9f * Y1, 0.88f * H), FVector(X1, 0.9f * Y1, 0.88f * H), Theme.Glass); }
				if (Faces(FVector(-1.f, 0.f, 0.f), FVector(-X1, 0.f, 1.f))) { Quad(FVector(-X1, 0.8f * Y1, 0.55f * H), FVector(-X1, -0.8f * Y1, 0.55f * H), FVector(-X1, -0.8f * Y1, 0.85f * H), FVector(-X1, 0.8f * Y1, 0.85f * H), Theme.Glass); }
				Wheels(0.32f * L, -0.30f * L, Y1, 0.48f);
				break;
			case EDriveShape::Bicycle:
				Shadow(0.8f, 0.2f, 0.3f);
				Disc(FVector(0.52f, 0.f, 0.34f), 0.34f, Theme.Tyre); Disc(FVector(-0.52f, 0.f, 0.34f), 0.34f, Theme.Tyre);
				Person(0.55f, 1.35f, 0.20f, Paint, FMath::Max(H, 1.6f));
				break;
			case EDriveShape::Pedestrian:
				Shadow(0.22f, 0.22f, 0.3f);
				Person(0.05f, 1.45f, 0.24f, Paint, FMath::Max(H, 1.5f));
				break;
			}
		}

		/** Camera position in the vehicle frame of an object (for the painting order). */
		FVector2D CameraIn(const FDriveObject& A) const
		{
			const FVector2D D(Cam.Pos.X - A.Pos.X, Cam.Pos.Y - A.Pos.Y);
			const float Co = FMath::Cos(A.Yaw), Si = FMath::Sin(A.Yaw);
			return FVector2D(Co * D.X + Si * D.Y, -Si * D.X + Co * D.Y);
		}

	private:
		struct FStation { float X, W, Top; };      // fractions of length, half width and height

		static FLinearColor Mix(const FLinearColor& A, const FLinearColor& B, float T)
		{
			return FLinearColor(A.R + (B.R - A.R) * T, A.G + (B.G - A.G) * T, A.B + (B.B - A.B) * T, A.A + (B.A - A.A) * T);
		}
		static FVector Ground(const FVector2D& P) { return FVector(P.X, P.Y, 0.f); }
		static float Dot(const FVector& A, const FVector& B) { return A.X * B.X + A.Y * B.Y + A.Z * B.Z; }
		FVector ToCamera(const FVector& P) const { const FVector D = P - Cam.Pos; return FVector(Dot(D, F), Dot(D, R), Dot(D, U)); }
		FDriveVertex Screen(const FVector& C, const FLinearColor& Col) const
		{
			return { FVector2D(0.5f * Cam.Size.X + Focal * C.Y / C.X, 0.5f * Cam.Size.Y - Focal * C.Z / C.X), Col };
		}
		FVector World(const FVector& P) const { return FVector(O->Pos.X + CosY * P.X - SinY * P.Y, O->Pos.Y + SinY * P.X + CosY * P.Y, P.Z); }
		FVector Turn(const FVector& D) const { return FVector(CosY * D.X - SinY * D.Y, SinY * D.X + CosY * D.Y, D.Z); }
		bool Faces(const FVector& Normal, const FVector& Point) const { return Dot(Turn(Normal), Cam.Pos - World(Point)) > 0.f; }

		FLinearColor Shade(const FLinearColor& C, const FVector& NormalLocal) const
		{
			// light from above, slightly from the left behind the camera
			const FVector N = Turn(NormalLocal);
			const float K = 0.66f + 0.36f * FMath::Max(0.f, Dot(N, FVector(-0.45f, 0.30f, 0.84f)));
			return FLinearColor(FMath::Min(1.f, C.R * K), FMath::Min(1.f, C.G * K), FMath::Min(1.f, C.B * K), Alpha);
		}

		/** One-sided face of the current object; corners in the vehicle frame, any winding, Out = a point inside the part. */
		void Face(const TArray<FVector>& P, const FVector& Inside, const FLinearColor& C)
		{
			const FVector A = P[1] - P[0], B = P[2] - P[0];
			FVector N(A.Y * B.Z - A.Z * B.Y, A.Z * B.X - A.X * B.Z, A.X * B.Y - A.Y * B.X);
			const float L = FMath::Sqrt(Dot(N, N));
			if (L < 1e-6f) return;
			N = N * (1.f / L);
			if (Dot(N, P[0] - Inside) < 0.f) { N = N * -1.f; }
			if (!Faces(N, P[0])) return;
			TArray<FVector> Q;
			for (const FVector& V : P) { Q.Add(World(V)); }
			Poly(Q, Shade(C, N));
		}
		void Quad(const FVector& A, const FVector& B, const FVector& C, const FVector& D, const FLinearColor& Col)
		{
			TArray<FVector> Q; Q.Add(World(A)); Q.Add(World(B)); Q.Add(World(C)); Q.Add(World(D));
			FLinearColor K = Col; K.A = Alpha;
			Poly(Q, K);
		}
		static TArray<FVector> Four(const FVector& A, const FVector& B, const FVector& C, const FVector& D)
		{
			TArray<FVector> Q; Q.Add(A); Q.Add(B); Q.Add(C); Q.Add(D); return Q;
		}

		void Shadow(float X, float Y, float Soft)
		{
			const FLinearColor In(0.f, 0.f, 0.f, Theme.Shadow * Alpha), Edge(0.f, 0.f, 0.f, 0.f);
			const FVector2D I[4] = { FVector2D(X, Y), FVector2D(-X, Y), FVector2D(-X, -Y), FVector2D(X, -Y) };
			const float Xo = X + Soft, Yo = Y + Soft;
			const FVector2D E[4] = { FVector2D(Xo, Yo), FVector2D(-Xo, Yo), FVector2D(-Xo, -Yo), FVector2D(Xo, -Yo) };
			TArray<FVector> Q; TArray<FLinearColor> C;
			for (const FVector2D& P : I) { Q.Add(World(Ground(P))); C.Add(In); }
			Poly(Q, C, false);
			for (int32 i = 0; i < 4; ++i)
			{
				const int32 j = (i + 1) % 4;
				TArray<FLinearColor> Ce; Ce.Add(In); Ce.Add(In); Ce.Add(Edge); Ce.Add(Edge);
				TArray<FVector> Qe; Qe.Add(World(Ground(I[i]))); Qe.Add(World(Ground(I[j]))); Qe.Add(World(Ground(E[j]))); Qe.Add(World(Ground(E[i])));
				Poly(Qe, Ce, false);
			}
		}

		/** Body made of cross sections along the vehicle (bottom at Z0 * H). */
		void Loft(const TArray<FStation>& S, float Z0, const FLinearColor& C)
		{
			const float L = O->L, Y = 0.5f * O->W, H = O->H, B = Z0 * H;
			const FVector Inside(0.f, 0.f, 0.35f * H);
			const int32 N = S.Num();
			auto P = [&](int32 i, float Side, bool bTop) { return FVector(S[i].X * L, Side * S[i].W * Y, bTop ? S[i].Top * H : B); };
			Face(Four(P(0, 1.f, false), P(0, -1.f, false), P(0, -1.f, true), P(0, 1.f, true)), Inside, C);
			Face(Four(P(N - 1, 1.f, false), P(N - 1, -1.f, false), P(N - 1, -1.f, true), P(N - 1, 1.f, true)), Inside, C);
			for (int32 i = 0; i + 1 < N; ++i)
			{
				for (float Side : { 1.f, -1.f }) { Face(Four(P(i, Side, false), P(i + 1, Side, false), P(i + 1, Side, true), P(i, Side, true)), Inside, C); }
			}
			for (int32 i = 0; i + 1 < N; ++i) { Face(Four(P(i, 1.f, true), P(i, -1.f, true), P(i + 1, -1.f, true), P(i + 1, 1.f, true)), Inside, C); }
		}

		/** Glass house on top of a body: windows all round, painted roof. */
		void Cabin(float Xf, float Xr, float Yb, float Zb, float Xf2, float Xr2, float Yt, float Zt, const FLinearColor& Roof)
		{
			const FVector Inside(0.5f * (Xf2 + Xr2), 0.f, 0.5f * (Zb + Zt));
			const FVector A(Xf, Yb, Zb), B(Xf, -Yb, Zb), C(Xr, -Yb, Zb), D(Xr, Yb, Zb), E(Xf2, Yt, Zt), G(Xf2, -Yt, Zt), I(Xr2, -Yt, Zt), J(Xr2, Yt, Zt);
			Face(Four(A, B, G, E), Inside, Theme.Glass); Face(Four(C, D, J, I), Inside, Theme.Glass);
			Face(Four(A, D, J, E), Inside, Theme.Glass); Face(Four(B, C, I, G), Inside, Theme.Glass);
			Face(Four(E, G, I, J), Inside, Roof);
		}

		void Box(float X0, float X1, float Y, float Z0, float Z1, const FLinearColor& Sides, const FLinearColor& Top)
		{
			const FVector Inside(0.5f * (X0 + X1), 0.f, 0.5f * (Z0 + Z1));
			Face(Four(FVector(X0, Y, Z0), FVector(X0, -Y, Z0), FVector(X0, -Y, Z1), FVector(X0, Y, Z1)), Inside, Sides);
			Face(Four(FVector(X1, Y, Z0), FVector(X1, -Y, Z0), FVector(X1, -Y, Z1), FVector(X1, Y, Z1)), Inside, Sides);
			Face(Four(FVector(X0, Y, Z0), FVector(X1, Y, Z0), FVector(X1, Y, Z1), FVector(X0, Y, Z1)), Inside, Sides);
			Face(Four(FVector(X0, -Y, Z0), FVector(X1, -Y, Z0), FVector(X1, -Y, Z1), FVector(X0, -Y, Z1)), Inside, Sides);
			Face(Four(FVector(X0, Y, Z1), FVector(X0, -Y, Z1), FVector(X1, -Y, Z1), FVector(X1, Y, Z1)), Inside, Top);
		}

		/** Load box from B1 back to B0 and, if C1 > C0, a cab from C0 to C1. The part farther from the camera comes first. */
		void TruckParts(float B1, float B0, float C1, float C0, float Y, float H, const FLinearColor& Paint, const FLinearColor& Cargo)
		{
			const bool bCab = C1 - C0 > 0.5f;
			auto Load = [&]()
			{
				if (B1 - B0 < 0.3f) return;
				Box(B1, B0, 0.80f * Y, 0.50f, 1.05f, Theme.Tyre, Theme.Tyre);
				Wheels(B0 + 0.24f * (B1 - B0), B0 + 0.24f * (B1 - B0) - 1.3f < B0 ? B0 + 0.6f : B0 + 0.24f * (B1 - B0) - 1.3f, 0.97f * Y, 0.48f);
				Box(B1, B0, Y, 1.02f, H, Cargo, Cargo);
				if (Faces(FVector(-1.f, 0.f, 0.f), FVector(B0, 0.f, 1.f)))
				{
					for (float S : { 1.f, -1.f }) { Quad(FVector(B0, S * 0.93f * Y, 0.84f), FVector(B0, S * 0.66f * Y, 0.84f), FVector(B0, S * 0.66f * Y, 1.0f), FVector(B0, S * 0.93f * Y, 1.0f), Rgb(205, 45, 45)); }
				}
			};
			auto Cab = [&]()
			{
				const float Hc = FMath::Clamp(0.93f * H, 2.2f, 3.5f), Zw = 0.50f * Hc;
				const FVector Inside(0.5f * (C0 + C1), 0.f, 0.5f * Hc);
				Wheels(C1 - 0.38f * (C1 - C0) - 0.1f, C1 - 0.38f * (C1 - C0) - 0.1f, 0.97f * Y, 0.48f);
				Box(C1, C0, 0.97f * Y, 0.45f, Zw, Paint, Paint);
				const float Xt = C1 - 0.14f * (C1 - C0);
				// upper part with a slanted windscreen
				Face(Four(FVector(C0, 0.97f * Y, Zw), FVector(C0, -0.97f * Y, Zw), FVector(C0, -0.90f * Y, Hc), FVector(C0, 0.90f * Y, Hc)), Inside, Paint);
				for (float S : { 1.f, -1.f })
				{
					Face(Four(FVector(C1, S * 0.97f * Y, Zw), FVector(C0, S * 0.97f * Y, Zw), FVector(C0, S * 0.90f * Y, Hc), FVector(Xt, S * 0.90f * Y, Hc)), Inside, Paint);
					if (Faces(FVector(0.f, S, 0.05f), FVector(C0, S * 0.97f * Y, Zw)))
					{
						const float Xa = C1 - 0.10f * (C1 - C0), Xb = C0 + 0.38f * (C1 - C0);
						Quad(FVector(Xa, S * 0.975f * Y, Zw + 0.04f * Hc), FVector(Xb, S * 0.975f * Y, Zw + 0.04f * Hc), FVector(Xb, S * 0.94f * Y, Zw + 0.28f * Hc), FVector(Xa - 0.1f, S * 0.94f * Y, Zw + 0.28f * Hc), Theme.Glass);
					}
				}
				Face(Four(FVector(C1, 0.97f * Y, Zw), FVector(C1, -0.97f * Y, Zw), FVector(Xt, -0.90f * Y, Hc), FVector(Xt, 0.90f * Y, Hc)), Inside, Theme.Glass);
				Face(Four(FVector(Xt, 0.90f * Y, Hc), FVector(Xt, -0.90f * Y, Hc), FVector(C0, -0.90f * Y, Hc), FVector(C0, 0.90f * Y, Hc)), Inside, Paint);
			};
			const bool bCameraInFront = CameraIn(*O).X > 0.5f * (B1 + C0);
			if (bCab && !bCameraInFront) { Cab(); }
			Load();
			if (bCab && bCameraInFront) { Cab(); }
		}

		void Lights(float H)
		{
			const float X = 0.5f * O->L, Y = 0.5f * O->W;
			if (Faces(FVector(-1.f, 0.f, 0.f), FVector(-X, 0.f, 0.5f)))
			{
				for (float S : { 1.f, -1.f }) { Quad(FVector(-X, S * 0.76f * Y, 0.40f * H), FVector(-X, S * 0.36f * Y, 0.40f * H), FVector(-X, S * 0.36f * Y, 0.475f * H), FVector(-X, S * 0.76f * Y, 0.475f * H), Rgb(210, 48, 48)); }
			}
			if (Faces(FVector(1.f, 0.f, 0.f), FVector(X, 0.f, 0.5f)))
			{
				for (float S : { 1.f, -1.f }) { Quad(FVector(X, S * 0.70f * Y, 0.31f * H), FVector(X, S * 0.38f * Y, 0.31f * H), FVector(X, S * 0.38f * Y, 0.385f * H), FVector(X, S * 0.70f * Y, 0.385f * H), Rgb(252, 252, 246)); }
			}
		}

		void Wheels(float Xa, float Xb, float Y, float Rad)
		{
			for (float S : { 1.f, -1.f })
			{
				if (!Faces(FVector(0.f, S, 0.f), FVector(0.f, S * Y, Rad))) continue;
				Disc(FVector(Xa, S * (Y + 0.01f), Rad), Rad, Theme.Tyre);
				if (FMath::Abs(Xa - Xb) > 0.2f) { Disc(FVector(Xb, S * (Y + 0.01f), Rad), Rad, Theme.Tyre); }
			}
		}
		/** Upright disc in the vehicle's length direction. */
		void Disc(const FVector& C, float Rad, const FLinearColor& Col)
		{
			TArray<FVector> Q;
			for (int32 i = 0; i < 14; ++i) { const float A = 2.f * PI * i / 14; Q.Add(World(FVector(C.X + Rad * FMath::Cos(A), C.Y, C.Z + Rad * FMath::Sin(A)))); }
			FLinearColor K = Col; K.A = Alpha;
			Poly(Q, K);
		}
		/** Tapered body and a round head, always facing the camera. */
		void Person(float Z0, float Z1, float Rad, const FLinearColor& Paint, float Height)
		{
			const float K = Height / 1.75f;
			const FVector C = World(FVector(0.f, 0.f, 0.f));
			TArray<FVector> Q;
			const float Shape[8][2] = { { -0.55f, 0.f }, { 0.55f, 0.f }, { 0.85f, 0.45f }, { 1.f, 0.82f }, { 0.62f, 1.f }, { -0.62f, 1.f }, { -1.f, 0.82f }, { -0.85f, 0.45f } };
			for (const auto& P : Shape) { Q.Add(C + R * (P[0] * Rad * K) + FVector(0.f, 0.f, (Z0 + (Z1 - Z0) * P[1]) * K)); }
			Poly(Q, Shade(Paint, FVector(0.f, 0.f, 0.6f)));
			TArray<FVector> Hd;
			for (int32 i = 0; i < 14; ++i) { const float A = 2.f * PI * i / 14; Hd.Add(C + FVector(0.f, 0.f, (Z1 + 0.17f) * K) + (R * FMath::Cos(A) + U * FMath::Sin(A)) * (0.14f * K)); }
			Poly(Hd, Shade(Paint, FVector(0.f, 0.f, 1.f)));
		}

		/** Soft outer edges of a wide ribbon segment (not between its segments, where they would show as stripes). */
		void RibbonRim(const FVector2D& L0, const FVector2D& L1, const FVector2D& R0, const FVector2D& R1, const FLinearColor& C0, const FLinearColor& C1)
		{
			const float K = 0.06f;
			FLinearColor E0 = C0, E1 = C1; E0.A = 0.f; E1.A = 0.f;
			const FVector2D D0 = (L0 - R0) * K, D1 = (L1 - R1) * K;
			TArray<FLinearColor> C; C.Add(C0); C.Add(C1); C.Add(E1); C.Add(E0);
			Poly(Four(Ground(L0), Ground(L1), Ground(L1 + D1), Ground(L0 + D0)), C, false);
			Poly(Four(Ground(R0), Ground(R1), Ground(R1 - D1), Ground(R0 - D0)), C, false);
		}

		const FDriveCamera& Cam;
		const FDriveTheme& Theme;
		TArray<FDriveBatch>& Out;
		FVector F, R, U;
		float Focal = 1.f;
		const FDriveObject* O = nullptr;
		float CosY = 1.f, SinY = 0.f, Alpha = 1.f;
	};

	void Footprint(const FDriveObject& O, FVector2D (&C)[4])
	{
		const float Co = FMath::Cos(O.Yaw), Si = FMath::Sin(O.Yaw), X = 0.5f * O.L, Y = 0.5f * O.W;
		const FVector2D P[4] = { FVector2D(X, Y), FVector2D(-X, Y), FVector2D(-X, -Y), FVector2D(X, -Y) };
		for (int32 i = 0; i < 4; ++i) { C[i] = FVector2D(O.Pos.X + Co * P[i].X - Si * P[i].Y, O.Pos.Y + Si * P[i].X + Co * P[i].Y); }
	}

	/** True if A hides B: a side of one footprint separates the two, and the camera is on A's side of it. */
	bool IsInFront(const FDriveObject& A, const FDriveObject& B, const FVector2D& Cam)
	{
		FVector2D Ca[4], Cb[4];
		Footprint(A, Ca); Footprint(B, Cb);
		float Best = 0.f; bool bFront = false;
		for (int32 Which = 0; Which < 2; ++Which)
		{
			const float Yaw = Which == 0 ? A.Yaw : B.Yaw;
			for (int32 k = 0; k < 2; ++k)
			{
				const FVector2D N = k == 0 ? FVector2D(FMath::Cos(Yaw), FMath::Sin(Yaw)) : FVector2D(-FMath::Sin(Yaw), FMath::Cos(Yaw));
				float A0 = 1e9f, A1 = -1e9f, B0 = 1e9f, B1 = -1e9f;
				for (int32 i = 0; i < 4; ++i)
				{
					const float Pa = N.X * Ca[i].X + N.Y * Ca[i].Y, Pb = N.X * Cb[i].X + N.Y * Cb[i].Y;
					A0 = FMath::Min(A0, Pa); A1 = FMath::Max(A1, Pa); B0 = FMath::Min(B0, Pb); B1 = FMath::Max(B1, Pb);
				}
				const float C = N.X * Cam.X + N.Y * Cam.Y;
				const float GapAB = B0 - A1, GapBA = A0 - B1;       // A below B on this axis / above
				const float Gap = FMath::Max(GapAB, GapBA);
				if (Gap <= Best) continue;
				const float Mid = GapAB > GapBA ? 0.5f * (A1 + B0) : 0.5f * (B1 + A0);
				Best = Gap;
				bFront = (GapAB > GapBA) == (C < Mid);
			}
		}
		if (Best > 0.f) return bFront;
		const FVector2D Da(A.Pos.X - Cam.X, A.Pos.Y - Cam.Y), Db(B.Pos.X - Cam.X, B.Pos.Y - Cam.Y);   // touching boxes: the nearer centre
		return Da.X * Da.X + Da.Y * Da.Y < Db.X * Db.X + Db.Y * Db.Y;
	}
}

void BuildDrivePicture(const FDriveFrame& Frame, const FDriveCamera& Camera, bool bDark, TArray<FDriveBatch>& Out)
{
	Out.Reset();
	if (Camera.Size.X < 8.f || Camera.Size.Y < 8.f) return;
	const FDriveTheme Theme = MakeDriveTheme(bDark);
	FDrivePainter Painter(Camera, Theme, Out);

	Painter.NewBatch();
	Painter.Background();
	for (const FDriveStrip& S : Frame.Strips) { Painter.Ribbon(S.Points, S.Width, Theme.Marking); }
	FLinearColor Path = Frame.bGapTooSmall ? Theme.PathWarning : Theme.Path;
	Path.A = Frame.bGapTooSmall ? 0.80f : 0.55f;
	Painter.Ribbon(Frame.Path, Frame.PathWidth, Path, Frame.bGapTooSmall ? 0.75f : 0.25f);

	// Objects back to front: an object is painted when nothing unpainted lies behind it
	const int32 N = Frame.Objects.Num();
	const FVector2D Cam(Camera.Pos.X, Camera.Pos.Y);
	TArray<int32> Left;
	for (int32 i = 0; i < N; ++i) { Left.Add(i); }
	auto Dist = [&](int32 i) { const FVector2D& P = Frame.Objects[i].Pos; return (P.X - Cam.X) * (P.X - Cam.X) + (P.Y - Cam.Y) * (P.Y - Cam.Y); };
	while (Left.Num() > 0)
	{
		int32 Pick = -1, Farthest = 0;
		for (int32 a = 0; a < Left.Num(); ++a)
		{
			if (Dist(Left[a]) > Dist(Left[Farthest])) { Farthest = a; }
			bool bHides = false;
			for (int32 b = 0; b < Left.Num() && !bHides; ++b)
			{
				bHides = a != b && IsInFront(Frame.Objects[Left[a]], Frame.Objects[Left[b]], Cam);
			}
			if (!bHides && (Pick < 0 || Dist(Left[a]) > Dist(Left[Pick]))) { Pick = a; }
		}
		if (Pick < 0) { Pick = Farthest; }                  // cyclic overlap (rare)
		Painter.NewBatch();
		Painter.Object(Frame.Objects[Left[Pick]]);
		Left.RemoveAt(Pick);
	}

	if (Frame.Departure != 0.f)
	{
		Painter.NewBatch();
		Painter.SideAlert(Frame.Departure > 0.f);
	}
}
