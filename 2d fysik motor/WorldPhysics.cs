using Raylib_cs;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Text;
using System.Threading.Tasks;
using static System.Runtime.InteropServices.JavaScript.JSType;

namespace _2d_fysik_motor
{
    // Hanterar fysikvärldens kroppar, simulering, kollisioner och ritning.
    internal class WorldPhysics
    {
        // Alla kroppar som ingår i simuleringen.
        public List<PhysicsObject> Bodies { get; } = new List<PhysicsObject>();

        // Gravitationsacceleration i världens koordinater.
        public Vector2D Gravity { get; set; } = new Vector2D(0, 980f); // Standard-gravitation

        // Statiska väggar som håller kropparna inom fönstrets gränser.
        private readonly List<PhysicsObject> _screenWalls = new List<PhysicsObject>();

        // Sparar fönstrets senaste storlek så väggarna bara byggs om vid behov.
        private float _wallScreenWidth = float.NaN;
        private float _wallScreenHeight = float.NaN;

        private HashSet<PhysicsObject> gravityRotatedThisStep = new();

        // Skapar en kropp med nollrotation, lägger till den i världen och returnerar den.
        public PhysicsObject AddBody(Vector2D position, float mass, float friction, float? radius, float? width, float? height, ObjectType objectType)
        {
            PhysicsObject body = new PhysicsObject(position, mass, friction, 0f, radius, width.GetValueOrDefault(), height.GetValueOrDefault(), objectType);
            Bodies.Add(body);
            return body;
        }

        // Stegar fysiken framåt och hanterar kroppskollisioner för en bildruta.
        public void Step(float deltaTime, float screenWidth, float screenHeight)
        {

            if (deltaTime <= 0f)
                return;


            deltaTime = MathF.Min(deltaTime, 0.05f);
            // Säkerställer att de statiska väggarna matchar fönstrets storlek.
            UpdateScreenWalls(screenWidth, screenHeight);

            gravityRotatedThisStep.Clear();

            // Lägg på gravitation och integrera varje kropps rörelse.
            foreach (var body in Bodies)
            {
                // Omvandlar gravitationsaccelerationen till kraft med F = m * a.
                body.AddForce(Gravity * body.Mass);

                body.Update(deltaTime);
            }
            const int solverIterations = 6;
            for (int iteration = 0; iteration < solverIterations; iteration++)
            {
                // Testar varje par av kroppar en gång och löser eventuella kollisioner.
                for (int i = 0; i < Bodies.Count; i++)
                {
                    for (int j = i + 1; j < Bodies.Count; j++)
                    {
                        PhysicsObject a = Bodies[i];
                        PhysicsObject b = Bodies[j];

                        if (TryGetCollision(a, b, out Vector2D normal, out float penetration, out Vector2D contactPoint))
                        {
                            ResolveCollision(a, b, normal, penetration, contactPoint);
                        }
                    }
                }
            }

            // Testar kropparna mot de statiska väggarna runt fönstret.
            foreach (PhysicsObject body in Bodies)
            {
                if (body.IsStatic)
                    continue;

                foreach (PhysicsObject wall in _screenWalls)
                {
                    if (TryGetCollision(body, wall, out Vector2D normal, out float penetration, out Vector2D contactPoint))
                        ResolveCollision(body, wall, normal, penetration, contactPoint);
                }
            }
        }

        // Bygger om de statiska fönsterväggarna när fönstrets storlek ändras.
        private void UpdateScreenWalls(float width, float height)
        {
            if (width == _wallScreenWidth && height == _wallScreenHeight)
                return;

            const float thickness = 500f;
            _screenWalls.Clear();
            _screenWalls.Add(new PhysicsObject(new Vector2D(-thickness / 2f, height / 2f), 0f, 1f, 0f, null, thickness, height + thickness * 2f, ObjectType.Box));
            _screenWalls.Add(new PhysicsObject(new Vector2D(width + thickness / 2f, height / 2f), 0f, 1f, 0f, null, thickness, height + thickness * 2f, ObjectType.Box));
            _screenWalls.Add(new PhysicsObject(new Vector2D(width / 2f, -thickness / 2f), 0f, 1f, 0f, null, width + thickness * 2f, thickness, ObjectType.Box));
            _screenWalls.Add(new PhysicsObject(new Vector2D(width / 2f, height + thickness / 2f), 0f, 1f, 0f, null, width + thickness * 2f, thickness, ObjectType.Box));
            _wallScreenWidth = width;
            _wallScreenHeight = height;
        }




        // Korrigerar överlappning och beräknar kollisionsimpulser med studs och friktion.
        private void ResolveCollision(PhysicsObject a, PhysicsObject b, Vector2D normal, float penetration, Vector2D contactPoint)
        {
            float totalInverseMass = a.InverseMass + b.InverseMass;

            if (totalInverseMass <= 0)
                return;

            Vector2D rA = contactPoint - a.Position;
            Vector2D rB = contactPoint - b.Position;
            Vector2D velocityA = GetVelocityAtPoint(a, rA);
            Vector2D velocityB = GetVelocityAtPoint(b, rB);
            Vector2D relativeVelocity = velocityB - velocityA;
            float velocityAlongNormal = Vector2D.Dot(relativeVelocity, normal);

            // Positionskorrigering: 40 % per iteration (eftersom vi kör 6 iterationer).
            const float correctionPercent = 0.4f;
            const float slop = 0.5f;
           
            float correctionDepth = MathF.Max(penetration - slop, 0f);
            Vector2D correction = normal * (correctionDepth * correctionPercent / totalInverseMass);
            if (!a.IsStatic) a.Position -= correction * a.InverseMass;
            if (!b.IsStatic) b.Position += correction * b.InverseMass;

            if (velocityAlongNormal >= 0f)
                return;

            float crossNormalA = Cross(rA, normal);
            float crossNormalB = Cross(rB, normal);
            float normalDenominator = totalInverseMass +
                crossNormalA * crossNormalA * a.InverseInertia +
                crossNormalB * crossNormalB * b.InverseInertia;

            if (normalDenominator <= 0f)
                return;

            float restitution = Math.Clamp(MathF.Min(a.Restitution, b.Restitution), 0f, 1f);

            // Vilande kontakt ska inte studsa.
            const float restitutionThreshold = 60f;
            if (-velocityAlongNormal < restitutionThreshold)
                restitution = 0f;

            float normalImpulseMagnitude = -(1f + restitution) * velocityAlongNormal / normalDenominator;
            Vector2D normalImpulse = normal * normalImpulseMagnitude;

            ApplyCollisionImpulse(a, -1f, rA, normalImpulse);
            ApplyCollisionImpulse(b, 1f, rB, normalImpulse);

            velocityA = GetVelocityAtPoint(a, rA);
            velocityB = GetVelocityAtPoint(b, rB);
            relativeVelocity = velocityB - velocityA;

            // Friktionen verkar längs tangenten och begränsas av normalimpulsens storlek.
            Vector2D tangent = new Vector2D(-normal.Y, normal.X);
            float crossTangentA = Cross(rA, tangent);
            float crossTangentB = Cross(rB, tangent);
            float tangentDenominator = totalInverseMass +
                crossTangentA * crossTangentA * a.InverseInertia +
                crossTangentB * crossTangentB * b.InverseInertia;

            float frictionImpulseMagnitude = tangentDenominator > 0f
                ? -Vector2D.Dot(relativeVelocity, tangent) / tangentDenominator
                : 0f;
            float frictionCoefficient = MathF.Sqrt(MathF.Max(0f, a.Friction * b.Friction));
            float maxFrictionImpulse = normalImpulseMagnitude * frictionCoefficient;
            frictionImpulseMagnitude = Math.Clamp(frictionImpulseMagnitude, -maxFrictionImpulse, maxFrictionImpulse);
            Vector2D frictionImpulse = tangent * frictionImpulseMagnitude;
            // Rullmotstånd: bromsar gungning och rullning proportionellt mot kontaktkraften.
            float totalInverseInertia = a.InverseInertia + b.InverseInertia;
            if (totalInverseInertia > 0f && frictionCoefficient > 0f)
            {
                const float rollingResistanceFactor = 0.15f;
                float leverArm = MathF.Max(
                    a.IsStatic ? 0f : rA.Length(),
                    b.IsStatic ? 0f : rB.Length());

                float relativeAngularVelocity = b.AngularVelocity - a.AngularVelocity;
                float rollingImpulse = -relativeAngularVelocity / totalInverseInertia;
                float maxRollingImpulse = normalImpulseMagnitude * frictionCoefficient * leverArm * rollingResistanceFactor;

                rollingImpulse = Math.Clamp(rollingImpulse, -maxRollingImpulse, maxRollingImpulse);

                if (!a.IsStatic) a.AngularVelocity -= rollingImpulse * a.InverseInertia;
                if (!b.IsStatic) b.AngularVelocity += rollingImpulse * b.InverseInertia;
            }

            ApplyCollisionImpulse(a, -1f, rA, frictionImpulse);
            ApplyCollisionImpulse(b, 1f, rB, frictionImpulse);
        }

        // Beräknar 2D-kryssprodukten som ett skalärt värde.
        private static float Cross(Vector2D a, Vector2D b) => a.X * b.Y - a.Y * b.X;

        // Beräknar kroppens hastighet vid en punkt med hänsyn till rotation.
        private static Vector2D GetVelocityAtPoint(PhysicsObject body, Vector2D offset)
        {
            return body.Velocity + new Vector2D(-body.AngularVelocity * offset.Y, body.AngularVelocity * offset.X);
        }

        // Applicerar en impuls på både kroppens linjära och roterande rörelse.
        private static void ApplyCollisionImpulse(PhysicsObject body, float direction, Vector2D offset, Vector2D impulse)
        {
            if (body.IsStatic)
                return;

            body.Velocity += impulse * (direction * body.InverseMass);
            body.AngularVelocity += direction * Cross(offset, impulse) * body.InverseInertia;
        }

        // Ritar alla kroppar och visar deras hastighetsvektorer.
        public void DrawObjects()
        {
            foreach (var body in Bodies)
            {
                int bodyPositionX = (int)body.Position.X;
                int bodyPositionY = (int)body.Position.Y;
                switch (body.objectType)
                {
                    case ObjectType.Ball:
                        DrawEllipseBody(body);
                        break;
                    case ObjectType.Box:

                        Rectangle rectangle = new Rectangle(
                            body.Position.X,
                            body.Position.Y,
                            body.HalfWidth * 2f,
                            body.HalfHeight * 2f
                        );

                        Vector2 origin = new Vector2(
                            body.HalfWidth,
                            body.HalfHeight
                        );

                        Raylib.DrawRectanglePro(
                            rectangle,
                            origin,
                            body.Rotation * (180f / MathF.PI),
                            Color.DarkPurple
                        );

                        break;
                }

                Raylib.DrawLine(
                    (int)body.Position.X,
                    (int)body.Position.Y,
                    (int)(body.Position.X + body.Velocity.X * 0.1f),
                    (int)(body.Position.Y + body.Velocity.Y * 0.1f),
                    Color.Green
                );
            }
        }

        // Approximerar en roterad ellips med trianglar och kantlinjer.
        private static void DrawEllipseBody(PhysicsObject body)
        {
            const int segments = 128;

            float a = body.HalfWidth;
            float b = body.HalfHeight;

            float cos = MathF.Cos(body.Rotation);
            float sin = MathF.Sin(body.Rotation);

            // Börja vid den högra ändpunkten.
            Vector2D previous = new Vector2D(
                body.Position.X + a * cos,
                body.Position.Y + a * sin
            );

            for (int i = 1; i <= segments; i++)
            {
                // Vinkel från 0 till PI ger en halv ellips.
                float angle = MathF.PI * 2f * i / segments;

                // Punkter på en halv ellips i lokala koordinater.
                float localX = a * MathF.Cos(angle);
                float localY = b * MathF.Sin(angle);

                // Rotera punkten och flytta den till världens position.
                Vector2D current = new Vector2D(
                    body.Position.X + localX * cos - localY * sin,
                    body.Position.Y + localX * sin + localY * cos
                );



                // Rita bågens kant.
                Raylib.DrawLineV(
    new Vector2(previous.X, previous.Y),
    new Vector2(current.X, current.Y),
    Color.DarkPurple
);

                previous = current;
            }

            // Rita den raka undersidan.
            Vector2D point1 = new Vector2D(
                body.Position.X - a * cos,
                body.Position.Y - a * sin
            );

            Vector2D point2 = new Vector2D(
                body.Position.X + a * cos,
                body.Position.Y + a * sin
            );

            Raylib.DrawLine(
                (int)point1.X,
                (int)point1.Y,
                (int)point2.X,
                (int)point2.Y,
                Color.DarkPurple
            );
        }

        // Skapar punkter för respektive form och testar om kropparna överlappar.

        private bool TryGetCollision(
     PhysicsObject a,
     PhysicsObject b,
     out Vector2D normal,
     out float penetration,
     out Vector2D contactPoint)
        {
            normal = Vector2D.Zero;
            penetration = 0f;
            contactPoint = Vector2D.Zero;

            Vector2D[] pointsA = a.objectType == ObjectType.Ball
                ? GetCirclePoints(a)
                : GetBoxCorners(a);

            Vector2D[] pointsB = b.objectType == ObjectType.Ball
                ? GetCirclePoints(b)
                : GetBoxCorners(b);

            return TryGetPolygonCollision(
                pointsA, pointsB,
                pointsA, pointsB,
                out normal,
                out penetration,
                out contactPoint,
                a, b);
        }


        // Använder separerande axlar för att hitta överlappning, minsta penetration och normal.
        private bool TryGetPolygonCollision(
    Vector2D[] pointsA,
    Vector2D[] pointsB,
    Vector2D[] CircelpintsA,
    Vector2D[] CircelpintsB,
    out Vector2D normal,
    out float penetration,
    out Vector2D contactPoint,
    PhysicsObject a,
    PhysicsObject b)
        {
            normal = Vector2D.Zero;
            penetration = 0f;
            contactPoint = Vector2D.Zero;

            // ---------------------------------
            // CIRKEL MOT CIRKEL
            // ---------------------------------
            if (a.objectType == ObjectType.Ball &&
     b.objectType == ObjectType.Ball)
            {
                Vector2D centerDiff = b.Position - a.Position;
                float distance = centerDiff.Length();

                Vector2D centerDir = distance < 0.0001f ? new Vector2D(1f, 0f) : centerDiff / distance;

                float baseAngle = MathF.Atan2(centerDir.Y, centerDir.X);
                float bestAngle = baseAngle;
                float minOverlap = float.MaxValue;

                const int coarseSteps = 16;
                for (int i = 0; i <= coarseSteps; i++)
                {
                    float angle = baseAngle - MathF.PI * 0.5f + (MathF.PI * i / coarseSteps);
                    Vector2D axis = new Vector2D(MathF.Cos(angle), MathF.Sin(angle));

                    float radiusA = GetEllipseSupportRadius(a, axis);
                    float radiusB = GetEllipseSupportRadius(b, axis * -1f);
                    float overlap = radiusA + radiusB - Vector2D.Dot(centerDiff, axis);

                    if (overlap <= 0f)
                        return false; // Separerande axel hittad – ingen kollision.

                    if (overlap < minOverlap)
                    {
                        minOverlap = overlap;
                        bestAngle = angle;
                    }
                }

                // 2. Exakt ekvationslösning med Newtons metod på O'(vinkel) = 0.
                static void GetEllipseDerivatives(PhysicsObject body, float angle, out float g, out float gPrime, out float gDoublePrime)
                {
                    float alpha = angle - body.Rotation;
                    float cos = MathF.Cos(alpha);
                    float sin = MathF.Sin(alpha);
                    float cos2 = cos * cos;
                    float sin2 = sin * sin;

                    float a2 = body.HalfWidth * body.HalfWidth;
                    float b2 = body.HalfHeight * body.HalfHeight;
                    float diff = a2 - b2;

                    g = MathF.Sqrt(a2 * cos2 + b2 * sin2);
                    if (g < 0.0001f)
                    {
                        gPrime = 0f;
                        gDoublePrime = 0f;
                        return;
                    }

                    gPrime = -(diff * sin * cos) / g;
                    gDoublePrime = -(diff * (a2 * cos2 * cos2 - b2 * sin2 * sin2)) / (g * g * g);
                }

                for (int iter = 0; iter < 6; iter++)
                {
                    GetEllipseDerivatives(a, bestAngle, out _, out float gPrimeA, out float gDoublePrimeA);
                    GetEllipseDerivatives(b, bestAngle, out _, out float gPrimeB, out float gDoublePrimeB);

                    float cosAngle = MathF.Cos(bestAngle);
                    float sinAngle = MathF.Sin(bestAngle);

                    // Första- och andraderivatan av överlappsfunktionen O(vinkel).
                    float oPrime = gPrimeA + gPrimeB + (centerDiff.X * sinAngle - centerDiff.Y * cosAngle);
                    float oDoublePrime = gDoublePrimeA + gDoublePrimeB + (centerDiff.X * cosAngle + centerDiff.Y * sinAngle);

                    if (MathF.Abs(oDoublePrime) < 0.0001f)
                        break;

                    float step = Math.Clamp(oPrime / oDoublePrime, -0.5f, 0.5f);
                    bestAngle -= step;

                    if (MathF.Abs(step) < 0.00001f)
                        break;
                }

                // 3. Beräkna slutgiltig normal, penetration och kontaktpunkt vid den exakta vinkeln.
                normal = new Vector2D(MathF.Cos(bestAngle), MathF.Sin(bestAngle));
                float finalRadiusA = GetEllipseSupportRadius(a, normal);
                float finalRadiusB = GetEllipseSupportRadius(b, normal * -1f);
                penetration = finalRadiusA + finalRadiusB - Vector2D.Dot(centerDiff, normal);

                if (penetration <= 0f)
                    return false;

                Vector2D pointOnA = GetEllipseSupportPoint(a, normal);
                Vector2D pointOnB = GetEllipseSupportPoint(b, normal * -1f);
                contactPoint = (pointOnA + pointOnB) * 0.5f;

                return true;
            }

            // ---------------------------------
            // CIRKEL MOT BOX
            // ---------------------------------
          
            if (a.objectType != b.objectType)
            {
                PhysicsObject circle = a.objectType == ObjectType.Ball ? a : b;
                PhysicsObject box = a.objectType == ObjectType.Box ? a : b;

                float cosBox = MathF.Cos(box.Rotation);
                float sinBox = MathF.Sin(box.Rotation);

                // Ellipsens centrum i boxens lokala koordinater.
                Vector2D relative = circle.Position - box.Position;
                float localX = relative.X * cosBox + relative.Y * sinBox;
                float localY = -relative.X * sinBox + relative.Y * cosBox;

                // Riktning från ellipsen mot boxen längs boxens lokala X- och Y-axel.
                float signX = localX >= 0f ? -1f : 1f;
                float signY = localY >= 0f ? -1f : 1f;

                // 1. Testa boxens två egna axlar (X och Y) först.
                Vector2D worldAxisX = new Vector2D(signX * cosBox, signX * sinBox);
                float radiusX = GetEllipseSupportRadius(circle, worldAxisX);
                float overlapX = box.HalfWidth + radiusX - MathF.Abs(localX);
                if (overlapX <= 0f)
                    return false;

                Vector2D worldAxisY = new Vector2D(-signY * sinBox, signY * cosBox);
                float radiusY = GetEllipseSupportRadius(circle, worldAxisY);
                float overlapY = box.HalfHeight + radiusY - MathF.Abs(localY);
                if (overlapY <= 0f)
                    return false;

                Vector2D bestLocalNormal;
                float minOverlap;

                if (overlapX < overlapY)
                {
                    bestLocalNormal = new Vector2D(signX, 0f);
                    minOverlap = overlapX;
                }
                else
                {
                    bestLocalNormal = new Vector2D(0f, signY);
                    minOverlap = overlapY;
                }

                // 2. Testa hörnkvadranten (vinklarna mellan X-axeln och Y-axeln mot närmaste hörn).
                float minAngle, maxAngle;
                if (signX > 0f && signY > 0f)
                {
                    minAngle = 0f;
                    maxAngle = MathF.PI * 0.5f;
                }
                else if (signX < 0f && signY > 0f)
                {
                    minAngle = MathF.PI * 0.5f;
                    maxAngle = MathF.PI;
                }
                else if (signX < 0f && signY < 0f)
                {
                    minAngle = MathF.PI;
                    maxAngle = MathF.PI * 1.5f;
                }
                else
                {
                    minAngle = MathF.PI * 1.5f;
                    maxAngle = MathF.PI * 2f;
                }

                // Vektor från närmaste boxhörn till ellipsens centrum (i boxens lokala koordinater).
                float vx = localX - (-signX * box.HalfWidth);
                float vy = localY - (-signY * box.HalfHeight);

                float bestAngle = (minAngle + maxAngle) * 0.5f;
                float bestCornerOverlap = float.MaxValue;

                const int coarseSteps = 8;
                for (int i = 0; i <= coarseSteps; i++)
                {
                    float angle = minAngle + (maxAngle - minAngle) * i / coarseSteps;
                    float cosA = MathF.Cos(angle);
                    float sinA = MathF.Sin(angle);

                    Vector2D worldAxis = new Vector2D(
                        cosA * cosBox - sinA * sinBox,
                        cosA * sinBox + sinA * cosBox);

                    float overlap = GetEllipseSupportRadius(circle, worldAxis) + vx * cosA + vy * sinA;
                    if (overlap <= 0f)
                        return false; // Ellipsen missar hörnet i luften – ingen kollision.

                    if (overlap < bestCornerOverlap)
                    {
                        bestCornerOverlap = overlap;
                        bestAngle = angle;
                    }
                }

                static void GetEllipseDerivatives(PhysicsObject body, float angle, out float g, out float gPrime, out float gDoublePrime)
                {
                    float alpha = angle - body.Rotation;
                    float cos = MathF.Cos(alpha);
                    float sin = MathF.Sin(alpha);
                    float cos2 = cos * cos;
                    float sin2 = sin * sin;

                    float a2 = body.HalfWidth * body.HalfWidth;
                    float b2 = body.HalfHeight * body.HalfHeight;
                    float diff = a2 - b2;

                    g = MathF.Sqrt(a2 * cos2 + b2 * sin2);
                    if (g < 0.0001f)
                    {
                        gPrime = 0f;
                        gDoublePrime = 0f;
                        return;
                    }

                    gPrime = -(diff * sin * cos) / g;
                    gDoublePrime = -(diff * (a2 * cos2 * cos2 - b2 * sin2 * sin2)) / (g * g * g);
                }

                // Finjustera hörnnormalen med Newtons metod.
                for (int iter = 0; iter < 6; iter++)
                {
                    GetEllipseDerivatives(circle, bestAngle + box.Rotation, out _, out float gPrime, out float gDoublePrime);

                    float cosA = MathF.Cos(bestAngle);
                    float sinA = MathF.Sin(bestAngle);

                    float oPrime = gPrime - vx * sinA + vy * cosA;
                    float oDoublePrime = gDoublePrime - vx * cosA - vy * sinA;

                    if (MathF.Abs(oDoublePrime) < 0.0001f)
                        break;

                    float step = Math.Clamp(oPrime / oDoublePrime, -0.25f, 0.25f);
                    bestAngle = Math.Clamp(bestAngle - step, minAngle, maxAngle);

                    if (MathF.Abs(step) < 0.00001f)
                        break;
                }

                float finalCos = MathF.Cos(bestAngle);
                float finalSin = MathF.Sin(bestAngle);
                Vector2D finalWorldAxis = new Vector2D(
                    finalCos * cosBox - finalSin * sinBox,
                    finalCos * sinBox + finalSin * cosBox);

                float finalCornerOverlap = GetEllipseSupportRadius(circle, finalWorldAxis) + vx * finalCos + vy * finalSin;
                if (finalCornerOverlap <= 0f)
                    return false;

                if (finalCornerOverlap < minOverlap)
                {
                    minOverlap = finalCornerOverlap;
                    bestLocalNormal = new Vector2D(finalCos, finalSin);
                }

                // 3. Omvandla normalen till världskoordinater (från ellips mot box).
                Vector2D ellipseToBox = new Vector2D(
                    bestLocalNormal.X * cosBox - bestLocalNormal.Y * sinBox,
                    bestLocalNormal.X * sinBox + bestLocalNormal.Y * cosBox);

                // Normalen ska alltid peka från A mot B.
                normal = a.objectType == ObjectType.Ball
                    ? ellipseToBox
                    : ellipseToBox * -1f;

                penetration = minOverlap;

                // Kontaktpunkt = mittpunkten mellan ellipsens ytterpunkt och närmaste punkt på boxens yta.
                Vector2D pointOnEllipse = GetEllipseSupportPoint(circle, ellipseToBox);
                Vector2D relPoint = pointOnEllipse - box.Position;
                float epLocalX = Math.Clamp(relPoint.X * cosBox + relPoint.Y * sinBox, -box.HalfWidth, box.HalfWidth);
                float epLocalY = Math.Clamp(-relPoint.X * sinBox + relPoint.Y * cosBox, -box.HalfHeight, box.HalfHeight);

                Vector2D pointOnBox = box.Position + new Vector2D(
                    epLocalX * cosBox - epLocalY * sinBox,
                    epLocalX * sinBox + epLocalY * cosBox);

                contactPoint = (pointOnEllipse + pointOnBox) * 0.5f;

                return true;
            }

            // ---------------------------------
            // BOX MOT BOX (DIN BEFINTLIGA SAT)
            // ---------------------------------
            penetration = float.MaxValue;

            for (int shape = 0; shape < 2; shape++)
            {
                Vector2D[] points = shape == 0 ? pointsA : pointsB;

                for (int i = 0; i < points.Length; i++)
                {
                    Vector2D edge =
                        points[(i + 1) % points.Length] - points[i];

                    Vector2D axis =
                        new Vector2D(-edge.Y, edge.X).Normalized();

                    if (axis.Length() == 0f)
                        continue;

                    ProjectBox(pointsA, axis,
                        out float minA, out float maxA);

                    ProjectBox(pointsB, axis,
                        out float minB, out float maxB);

                    float overlap =
                        MathF.Min(maxA, maxB) - MathF.Max(minA, minB);

                    if (overlap < 0f)
                        return false;

                    if (overlap < penetration)
                    {
                        penetration = overlap;
                        normal = axis;
                    }
                }
            }

            Vector2D centerA = Vector2D.Zero;
            Vector2D centerB = Vector2D.Zero;

            foreach (Vector2D point in pointsA)
                centerA += point;

            foreach (Vector2D point in pointsB)
                centerB += point;

            centerA /= pointsA.Length;
            centerB /= pointsB.Length;

            if (Vector2D.Dot(centerB - centerA, normal) < 0f)
                normal *= -1f;

            contactPoint = GetContactPoint(pointsA, pointsB, normal);

            return true;
        }

        // Väljer ett ungefärligt kontaktläge mellan kropparnas stödytor.
        private Vector2D GetContactPoint(Vector2D[] pointsA, Vector2D[] pointsB, Vector2D normal)
        {
            Vector2D tangent = new Vector2D(-normal.Y, normal.X);
            GetSupportFeature(pointsA, normal, tangent, out float minTangentA, out float maxTangentA, out float normalA);
            GetSupportFeature(pointsB, normal * -1f, tangent, out float minTangentB, out float maxTangentB, out float normalB);

            float overlapMin = MathF.Max(minTangentA, minTangentB);
            float overlapMax = MathF.Min(maxTangentA, maxTangentB);
            float tangentPosition = overlapMin <= overlapMax
                ? (overlapMin + overlapMax) * 0.5f
                : (minTangentA + maxTangentA + minTangentB + maxTangentB) * 0.25f;

            return tangent * tangentPosition + normal * ((normalA + normalB) * 0.5f);
        }

   
        // Hämtar stödytans ytterpunkter längs tangenten och dess läge längs normalen.
        private void GetSupportFeature(
            Vector2D[] points,
            Vector2D supportDirection,
            Vector2D tangent,
            out float minTangent,
            out float maxTangent,
            out float normalPosition)
        {
            Vector2D normal = new Vector2D(tangent.Y, -tangent.X);
            float bestValue = Vector2D.Dot(points[0], supportDirection);
            for (int i = 1; i < points.Length; i++)
                bestValue = MathF.Max(bestValue, Vector2D.Dot(points[i], supportDirection));

            minTangent = float.MaxValue;
            maxTangent = float.MinValue;
            normalPosition = 0f;
            int supportCount = 0;

            for (int i = 0; i < points.Length; i++)
            {
                if (bestValue - Vector2D.Dot(points[i], supportDirection) > 0.15f)
                    continue;

                float tangentProjection = Vector2D.Dot(points[i], tangent);
                minTangent = MathF.Min(minTangent, tangentProjection);
                maxTangent = MathF.Max(maxTangent, tangentProjection);
                normalPosition += Vector2D.Dot(points[i], normal);
                supportCount++;
            }

            normalPosition /= supportCount;
        }

        // Projicerar polygonens punkter på en axel och hittar min- och maxvärdet.
        private void ProjectBox(Vector2D[] corners, Vector2D axis, out float min, out float max)
        {
            min = Vector2D.Dot(corners[0], axis);
            max = min;

            for (int i = 1; i < corners.Length; i++)
            {
                float projection =
                    Vector2D.Dot(corners[i], axis);

                if (projection < min)
                    min = projection;

                if (projection > max)
                    max = projection;
            }
        }
        private Vector2D[] GetCirclePoints(PhysicsObject body)
        {
            float rotation = body.Rotation;
            float radius = body.HalfWidth;

            float cos = MathF.Cos(rotation);
            float sin = MathF.Sin(rotation);

            Vector2D point1 = new Vector2D(
                body.Position.X - radius * cos,
                body.Position.Y - radius * sin
            );

            Vector2D point2 = new Vector2D(
                body.Position.X + radius * cos,
                body.Position.Y + radius * sin
            );

            return new Vector2D[] { point1, point2 };
        }
        private float GetEllipseSupportRadius(
    PhysicsObject body,
    Vector2D direction)
        {
            float cos = MathF.Cos(body.Rotation);
            float sin = MathF.Sin(body.Rotation);

            // Riktningen i ellipsens lokala koordinater.
            float localX = direction.X * cos + direction.Y * sin;
            float localY = -direction.X * sin + direction.Y * cos;

            float a = body.HalfWidth;
            float b = body.HalfHeight;

            return MathF.Sqrt(
                a * a * localX * localX +
                b * b * localY * localY
            );
        }

        // Ellipsens ytterpunkt i en given riktning (världskoordinater).
        private Vector2D GetEllipseSupportPoint(PhysicsObject body, Vector2D direction)
        {
            float cos = MathF.Cos(body.Rotation);
            float sin = MathF.Sin(body.Rotation);

            float localX = direction.X * cos + direction.Y * sin;
            float localY = -direction.X * sin + direction.Y * cos;

            float a = body.HalfWidth;
            float b = body.HalfHeight;

            float h = MathF.Sqrt(a * a * localX * localX + b * b * localY * localY);

            if (h < 0.0001f)
                return body.Position;

            float sx = a * a * localX / h;
            float sy = b * b * localY / h;

            return body.Position + new Vector2D(
                sx * cos - sy * sin,
                sx * sin + sy * cos);
        }

        // Beräknar den roterade boxens fyra hörn i världens koordinater.
        private Vector2D[] GetBoxCorners(PhysicsObject body)
        {
            float rotation = body.Rotation;

            float cos = MathF.Cos(rotation);
            float sin = MathF.Sin(rotation);

            float width = body.HalfWidth * 2f;
            float height = body.HalfHeight * 2f;

            Vector2D corner1 = new Vector2D(body.Position.X + (-width / 2f * cos - -height / 2f * sin), body.Position.Y + (-width / 2f * sin + -height / 2f * cos));

            Vector2D corner2 = new Vector2D(body.Position.X + (width / 2f * cos - -height / 2f * sin), body.Position.Y + (width / 2f * sin + -height / 2f * cos));

            Vector2D corner3 = new Vector2D(body.Position.X + (width / 2f * cos - height / 2f * sin), body.Position.Y + (width / 2f * sin + height / 2f * cos));

            Vector2D corner4 = new Vector2D(body.Position.X + (-width / 2f * cos - height / 2f * sin), body.Position.Y + (-width / 2f * sin + height / 2f * cos));

            return new Vector2D[]
            {
            corner1,
            corner2,
            corner3,
            corner4
            };
        }
    }
}